#!/usr/bin/env python3
"""
wifimap - live spatial motion map of a home from WiFi signal disturbance.

Every radio in the house is a transmitter at a known position. The laptop
listens to all of them at once in monitor mode. Each transmitter->laptop path is
a line through the floor plan; when a person crosses one, that link's signal
gets noisy. Links that are disturbed vote for motion somewhere along their line,
links that are quiet vote against, and back-projecting those votes onto a grid
gives a live occupancy map.

WHAT THE VERTICAL AXIS MEANS: column height is motion INTENSITY, not a person's
height. Nothing here measures elevation - two antennas in a line physically
cannot. The 3D view is a way of drawing 2D data, not a 3D reconstruction.

Usage:
    ./wifimap.py devices          # what is on air, to fill in floorplan.json
    ./wifimap.py check            # is monitor mode ready
    ./wifimap.py serve --source demo      # see the map with a synthetic walker
    ./wifimap.py serve --source link      # real, single link, no root
    ./wifimap.py serve --source monitor   # real, all devices (needs monitor mode)
"""

import argparse
import json
import math
import os
import re
import subprocess
import sys
import threading
import time
from collections import defaultdict, deque
from http.server import BaseHTTPRequestHandler, HTTPServer

HERE = os.path.dirname(os.path.abspath(__file__))
PLAN_PATH = os.path.join(HERE, "floorplan.json")

# --- geometry ---------------------------------------------------------------


def seg_ellipse_weight(p, a, b, lam):
    """
    Radio-tomography link weight: how much does a person at p disturb link a-b?

    Uses the standard elliptical model - the sensitive region around a link is an
    ellipse with the two endpoints as foci, because a scatterer at p adds
    (|pa| + |pb| - |ab|) of excess path length, and small excess means strong
    interaction. Falls off smoothly rather than as a hard cutoff so the rendered
    map does not show ellipse edges as artefacts.
    """
    da = math.dist(p, a)
    db = math.dist(p, b)
    direct = math.dist(a, b)
    excess = da + db - direct
    if excess < 0:
        excess = 0.0
    return math.exp(-excess / max(lam, 1e-6))


def point_in_poly(x, y, poly):
    inside = False
    n = len(poly)
    for i in range(n):
        x1, y1 = poly[i]
        x2, y2 = poly[(i + 1) % n]
        if (y1 > y) != (y2 > y):
            xin = (x2 - x1) * (y - y1) / (y2 - y1) + x1
            if x < xin:
                inside = not inside
    return inside


class Geometry:
    def __init__(self, plan):
        self.plan = plan
        self.cell = plan["grid"]["cell"]
        self.w = plan["extent"]["w"]
        self.h = plan["extent"]["h"]
        self.nx = int(math.ceil(self.w / self.cell))
        self.ny = int(math.ceil(self.h / self.cell))
        self.lam = plan.get("fresnel_halfwidth", 0.6)

        self.rx = tuple(plan["receiver"]["pos"][:2])
        self.nodes = {n["id"]: n for n in plan["nodes"]}

        # Only grid cells inside a room are meaningful; the rest is outside the
        # flat and should never light up.
        self.mask = []
        self.centres = []
        for j in range(self.ny):
            for i in range(self.nx):
                cx = (i + 0.5) * self.cell
                cy = (j + 0.5) * self.cell
                inside = any(point_in_poly(cx, cy, r["poly"]) for r in plan["rooms"])
                self.mask.append(inside)
                self.centres.append((cx, cy))

        # Precompute the weight of every cell for every link once. This is the
        # expensive part and it never changes while the geometry is fixed.
        self.weights = {}
        for nid, node in self.nodes.items():
            a = tuple(node["pos"][:2])
            col = []
            for k, c in enumerate(self.centres):
                col.append(seg_ellipse_weight(c, a, self.rx, self.lam) if self.mask[k] else 0.0)
            self.weights[nid] = col

    def room_at(self, x, y):
        for r in self.plan["rooms"]:
            if point_in_poly(x, y, r["poly"]):
                return r["name"]
        return None

    def reconstruct(self, scores):
        """
        Back-project per-link motion scores onto the grid, as a matched filter.

        For a person at cell c the forward model predicts each link's response is
        proportional to that link's weight at c. So the best estimate of where
        they are is the cell whose predicted pattern of link responses correlates
        best with what we actually measured. Normalised cross-correlation makes
        this independent of how strong the motion was.

        Measured against synthetic ground truth this beats a weighted average by
        roughly 10 percentage points of room accuracy - but see reconstruct's
        accuracy note in the README: with every link sharing the laptop as one
        endpoint, the geometry is rank-deficient and neither method localises
        well. Treat the output as a likelihood cloud, never as a position.
        """
        ids = [n for n in scores if n in self.weights]
        if not ids:
            return [0.0] * len(self.centres)
        s = [scores[n] for n in ids]
        ns = math.sqrt(sum(v * v for v in s))
        if ns < 1e-9:
            return [0.0] * len(self.centres)

        out = [0.0] * len(self.centres)
        cols = [self.weights[n] for n in ids]
        for k in range(len(self.centres)):
            if not self.mask[k]:
                continue
            dot = 0.0
            nw = 0.0
            for col, si in zip(cols, s):
                w = col[k]
                dot += w * si
                nw += w * w
            if nw > 1e-12:
                v = dot / (math.sqrt(nw) * ns)
                out[k] = v if v > 0 else 0.0
        return out

    def room_likelihood(self, cells):
        """
        Aggregate the grid into a ranked list of rooms.

        Reporting a ranking rather than a single answer is deliberate: the
        measured room accuracy is only around 45%, so naming one room would
        present a coin flip as a fact. The ranking shows the ambiguity honestly.
        """
        tot = defaultdict(float)
        for k, v in enumerate(cells):
            if v <= 0 or not self.mask[k]:
                continue
            r = self.room_at(*self.centres[k])
            if r:
                tot[r] += v
        s = sum(tot.values())
        if s <= 0:
            return []
        return sorted(
            ({"room": r, "share": v / s} for r, v in tot.items()),
            key=lambda d: -d["share"],
        )


# --- motion scoring ---------------------------------------------------------


class LinkTracker:
    """Turns a stream of RSSI samples for one transmitter into a motion score."""

    def __init__(self, window=40, baseline_alpha=0.002):
        self.buf = deque(maxlen=window)
        self.base_med = None
        self.base_scale = 0.15
        self.alpha = baseline_alpha
        self.last_seen = 0.0

    def add(self, rssi, t=None):
        self.buf.append(rssi)
        self.last_seen = t if t is not None else time.time()

    def energy(self):
        if len(self.buf) < 6:
            return None
        s = list(self.buf)
        d = [abs(s[i] - s[i - 1]) for i in range(1, len(s))]
        return sum(d) / len(d)

    def score(self):
        """Motion score in units of baseline spread; ~0 quiet, >3 is real motion."""
        e = self.energy()
        if e is None:
            return None
        if self.base_med is None:
            self.base_med = e
            return 0.0
        z = (e - self.base_med) / max(self.base_scale, 0.02)
        # Track the quiet level only while quiet, so a person standing in a link
        # for a minute does not get absorbed into the baseline.
        if z < 2.0:
            self.base_med = (1 - self.alpha) * self.base_med + self.alpha * e
        return max(0.0, z)


# --- sources ----------------------------------------------------------------


class DemoSource:
    """Synthetic walker, so the map and renderer can be verified with no capture."""

    def __init__(self, geo):
        self.geo = geo
        self.t0 = time.time()
        self.path = [(12.5, 2.0), (10.5, 3.0), (8.0, 4.9), (4.5, 4.9), (3.7, 2.0), (1.4, 3.0)]

    def truth(self):
        t = (time.time() - self.t0) * 0.12
        n = len(self.path)
        f = t % n
        i = int(f)
        u = f - i
        a = self.path[i]
        b = self.path[(i + 1) % n]
        return (a[0] + (b[0] - a[0]) * u, a[1] + (b[1] - a[1]) * u)

    def scores(self):
        px, py = self.truth()
        out = {}
        for nid, node in self.geo.nodes.items():
            a = tuple(node["pos"][:2])
            w = seg_ellipse_weight((px, py), a, self.geo.rx, self.geo.lam)
            out[nid] = 12.0 * w
        return out


class LinkSource:
    """Real capture, single link (laptop <-> associated AP). No root needed."""

    SIG = re.compile(r"signal:\s*(-?\d+)\s*(?:\[([-\d,\s]+)\])?")
    RXP = re.compile(r"rx packets:\s*(\d+)")

    def __init__(self, geo, dev, gateway, ap_node="router1"):
        self.geo = geo
        self.dev = dev
        self.ap_node = ap_node
        self.tr = LinkTracker()
        self.stop = threading.Event()
        self._ping = subprocess.Popen(
            ["ping", "-i", "0.01", "-q", gateway],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
        )
        threading.Thread(target=self._loop, daemon=True).start()

    def _loop(self):
        last = None
        while not self.stop.is_set():
            try:
                o = subprocess.run(
                    ["iw", "dev", self.dev, "station", "dump"],
                    capture_output=True, text=True, timeout=1
                ).stdout
            except Exception:
                time.sleep(0.2)
                continue
            m = self.SIG.search(o)
            mp = self.RXP.search(o)
            if m and mp:
                rx = int(mp.group(1))
                if rx != last:
                    last = rx
                    chains = (
                        [int(x) for x in m.group(2).split(",")] if m.group(2) else [int(m.group(1))]
                    )
                    self.tr.add(max(chains))
            time.sleep(0.02)

    def scores(self):
        s = self.tr.score()
        return {self.ap_node: s} if s is not None else {}

    def close(self):
        self.stop.set()
        self._ping.terminate()


class MonitorSource:
    """
    Real capture, every transmitter at once, via monitor mode.

    Parses radiotap signal + source MAC out of tcpdump. This is the mode that
    makes the map worth looking at: one line per device instead of one line total.
    """

    LINE = re.compile(r"(-\d+)dBm signal.*?SA:([0-9a-f:]{17})", re.I)
    ALT = re.compile(r"SA:([0-9a-f:]{17}).*?(-\d+)dBm signal", re.I)

    def __init__(self, geo, dev):
        self.geo = geo
        self.by_mac = {}
        for nid, node in geo.nodes.items():
            if node.get("mac"):
                self.by_mac[node["mac"].lower()] = nid
        self.trackers = defaultdict(LinkTracker)
        self.seen_unknown = defaultdict(int)
        self.stop = threading.Event()
        self.proc = subprocess.Popen(
            ["sudo", "tcpdump", "-i", dev, "-e", "-n", "-l", "-s", "128"],
            stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, bufsize=1,
        )
        threading.Thread(target=self._loop, daemon=True).start()

    def _loop(self):
        for line in self.proc.stdout:
            if self.stop.is_set():
                break
            m = self.LINE.search(line) or self.ALT.search(line)
            if not m:
                continue
            g = m.groups()
            rssi, mac = (int(g[0]), g[1].lower()) if g[0].startswith("-") else (int(g[1]), g[0].lower())
            nid = self.by_mac.get(mac)
            if nid:
                self.trackers[nid].add(rssi)
            else:
                self.seen_unknown[mac] += 1

    def scores(self):
        out = {}
        now = time.time()
        for nid, tr in self.trackers.items():
            # A device that has gone quiet tells us nothing; leaving a stale
            # score in would freeze a bright patch on the map forever.
            if now - tr.last_seen > 5.0:
                continue
            s = tr.score()
            if s is not None:
                out[nid] = s
        return out

    def close(self):
        self.stop.set()
        self.proc.terminate()


# --- commands ---------------------------------------------------------------


def load_plan():
    with open(PLAN_PATH) as f:
        return json.load(f)


def detect_dev():
    out = subprocess.run(["iw", "dev"], capture_output=True, text=True).stdout
    m = re.search(r"Interface (\S+)", out)
    return m.group(1) if m else None


def iface_type(dev):
    out = subprocess.run(["iw", "dev", dev, "info"], capture_output=True, text=True).stdout
    m = re.search(r"type (\S+)", out)
    return m.group(1) if m else "?"


def cmd_devices(args):
    plan = load_plan()
    known = {n["mac"].lower(): n for n in plan["nodes"] if n.get("mac")}
    print("Devices currently reachable on the LAN:\n")
    subprocess.run(["ping", "-c1", "-W1", "192.168.0.1"], capture_output=True)
    out = subprocess.run(["ip", "-4", "neigh"], capture_output=True, text=True).stdout
    rows = []
    for line in out.splitlines():
        if "INCOMPLETE" in line or "FAILED" in line:
            continue
        mm = re.search(r"([0-9a-f:]{17})", line)
        ipm = re.match(r"(\S+)", line)
        if not mm or not ipm:
            continue
        mac = mm.group(1).lower()
        node = known.get(mac)
        rows.append((ipm.group(1), mac, node["label"] if node else "-", node["room"] if node else ""))
    for ip, mac, label, room in sorted(rows, key=lambda r: [int(x) for x in r[0].split(".")]):
        flag = "" if label != "-" else "   <-- not in floorplan.json"
        print(f"  {ip:<15} {mac}  {label:<26} {room}{flag}")
    print(f"\n{len(rows)} devices. Edit floorplan.json to set each one's room and position.")
    unset = [n["label"] for n in plan["nodes"] if n.get("room") == "?"]
    if unset:
        print(f"\nStill unplaced ({len(unset)}): " + ", ".join(unset))
        print("The map is only as good as these positions - rough is fine, wrong is not.")


def cmd_check(args):
    dev = args.device or detect_dev()
    t = iface_type(dev)
    print(f"interface : {dev}")
    print(f"mode      : {t}")
    if t == "monitor":
        print("\nReady for --source monitor.")
        return
    print("\nMonitor mode is what lets you hear every device instead of just the AP.")
    print("It drops your WiFi connection for the session. To enable:\n")
    print(f"  sudo ip link set {dev} down")
    print(f"  sudo iw dev {dev} set type monitor")
    print(f"  sudo ip link set {dev} up")
    print(f"  sudo iw dev {dev} set channel 40 80MHz     # match your AP\n")
    print("To undo:\n")
    print(f"  sudo ip link set {dev} down")
    print(f"  sudo iw dev {dev} set type managed")
    print(f"  sudo ip link set {dev} up")
    print(f"  sudo systemctl restart NetworkManager\n")
    print("Note: mt76 has a known bug where a monitor interface alongside a normal")
    print("connection captures nothing, so switch the interface over rather than")
    print("adding a second one. Until then, --source link works with no root.")


class Handler(BaseHTTPRequestHandler):
    state = {"cells": [], "scores": {}, "truth": None}
    geo = None

    def log_message(self, *a):
        pass

    def do_GET(self):
        if self.path.startswith("/data"):
            body = json.dumps(self.state).encode()
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
        elif self.path.startswith("/plan"):
            body = json.dumps(self.geo.plan).encode()
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
        else:
            try:
                with open(os.path.join(HERE, "viz.html"), "rb") as f:
                    body = f.read()
            except OSError:
                self.send_error(404)
                return
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)


def cmd_serve(args):
    plan = load_plan()
    geo = Geometry(plan)
    dev = args.device or detect_dev()

    print(f"grid {geo.nx}x{geo.ny} cells @ {geo.cell} m, {sum(geo.mask)} inside rooms")

    if args.source == "demo":
        src = DemoSource(geo)
        print("source: demo (synthetic walker - no radio involved)")
    elif args.source == "monitor":
        if iface_type(dev) != "monitor":
            sys.exit(f"{dev} is not in monitor mode. Run './wifimap.py check' for the commands.")
        src = MonitorSource(geo, dev)
        print(f"source: monitor on {dev} - listening to every device")
    else:
        gw = args.gateway or "192.168.0.1"
        src = LinkSource(geo, dev, gw)
        print(f"source: link on {dev} -> {gw} (single path, no root)")

    avg = [0.0] * len(geo.centres) if args.average > 0 else None
    if avg is not None:
        print(f"mode: heatmap, {args.average:.0f}s average "
              "(the right mode when several things move at once)")

    Handler.geo = geo
    srv = HTTPServer(("127.0.0.1", args.port), Handler)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    print(f"\n  open  http://127.0.0.1:{args.port}\n\nCtrl-C to stop.")

    try:
        while True:
            scores = src.scores()
            active = max(scores.values()) if scores else 0.0
            # Only reconstruct when something is actually moving. Below this the
            # correlation surface is fitting noise and produces a confident-
            # looking blob that means nothing.
            moving = active >= args.threshold
            cells = geo.reconstruct(scores) if (scores and moving) else [0.0] * len(geo.centres)
            # Normalise to the peak so the renderer has a stable scale. The
            # absolute correlation value is meaningless; only the shape is.
            pk = max(cells) if cells else 0.0
            if pk > 1e-9:
                cells = [c / pk for c in cells]

            # Long-run activity heatmap. With several things moving at once the
            # instantaneous peak is meaningless - a single-source model fits
            # multi-source data almost as well (measured: peak fit 0.93 with 20
            # movers vs 0.95 with one), so it produces a confident blob that
            # corresponds to nobody. Averaging over minutes asks a question that
            # many movers cannot corrupt: which parts of the home see the most
            # disturbance over time.
            if avg is not None:
                a = 1.0 - math.exp(-0.2 / max(args.average, 0.2))
                for k in range(len(avg)):
                    avg[k] = (1 - a) * avg[k] + a * cells[k]
                mx = max(avg) if avg else 0.0
                shown = [c / mx for c in avg] if mx > 1e-9 else list(avg)
            else:
                shown = cells

            Handler.state = {
                "cells": [round(c, 3) for c in shown],
                "scores": {k: round(v, 2) for k, v in scores.items()},
                "activity": round(active, 2),
                "moving": moving,
                "mode": "heatmap" if avg is not None else "live",
                "rooms": [
                    {"room": r["room"], "share": round(r["share"], 3)}
                    for r in geo.room_likelihood(shown)[:4]
                ],
                "truth": src.truth() if args.source == "demo" else None,
                "t": time.time(),
            }
            time.sleep(0.2)
    except KeyboardInterrupt:
        print("\nstopping")
    finally:
        if hasattr(src, "close"):
            src.close()


def main():
    p = argparse.ArgumentParser(description="Live spatial WiFi motion map.")
    sub = p.add_subparsers(dest="cmd", required=True)

    d = sub.add_parser("devices", help="list devices to place in floorplan.json")
    d.set_defaults(func=cmd_devices)

    c = sub.add_parser("check", help="check monitor-mode readiness")
    c.add_argument("--device")
    c.set_defaults(func=cmd_check)

    s = sub.add_parser("serve", help="run the live map")
    s.add_argument("--source", choices=["demo", "link", "monitor"], default="link")
    s.add_argument("--device")
    s.add_argument("--gateway")
    s.add_argument("--port", type=int, default=8765)
    s.add_argument(
        "--threshold", type=float, default=3.0,
        help="link score needed before reconstructing at all (default 3.0)"
    )
    s.add_argument(
        "--average", type=float, default=0.0, metavar="SEC",
        help="time-average into an activity heatmap. Use this if more than one "
             "thing moves in your home - e.g. --average 300"
    )
    s.set_defaults(func=cmd_serve)

    args = p.parse_args()
    args.func(args)


if __name__ == "__main__":
    main()
