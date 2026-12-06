#!/usr/bin/env python3
"""
wifisense - WiFi motion sensing using per-chain RSSI from an associated link.

Works on any Linux WiFi card that reports signal strength via nl80211, with no
root, no monitor mode and no CSI support. Tested on MediaTek MT7921 (mt76).

The card cannot extract Channel State Information, so this uses the only channel
measurement it does expose: per-antenna RSSI, sampled while a low-rate ICMP
stream keeps frames flowing. Motion perturbs multipath, which moves RSSI.

Resolution is coarse (1 dBm quantisation, 2 antennas). This detects that
something moved. It does not locate, identify, or image anything.

Usage:
    ./wifisense.py calibrate          # learn the quiet baseline (room empty/still)
    ./wifisense.py monitor            # live motion detection
    ./wifisense.py record out.csv     # log raw samples for offline work
    ./wifisense.py analyze out.csv    # spectral analysis of a recording
"""

import argparse
import json
import math
import os
import re
import signal
import statistics
import subprocess
import sys
import time
from collections import deque

CONFIG_PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)), "baseline.json")

IS_TTY = sys.stdout.isatty()


def status(text):
    """Redraw an in-place status line, but only on a terminal.

    Piped or redirected, carriage returns do not overwrite, so every frame would
    be retained and a short run would produce tens of thousands of lines.
    """
    if IS_TTY:
        print(f"\r{text}", end="", flush=True)


def clear_status():
    if IS_TTY:
        print("\r" + " " * 100 + "\r", end="", flush=True)

# --- sampling ---------------------------------------------------------------

SIGNAL_RE = re.compile(r"signal:\s*(-?\d+)\s*(?:\[([-\d,\s]+)\])?")
RXPKT_RE = re.compile(r"rx packets:\s*(\d+)")
BITRATE_RE = re.compile(r"rx bitrate:\s*([\d.]+)")


class LinkSampler:
    """Polls nl80211 for per-chain RSSI, keeping only samples backed by a new frame."""

    def __init__(self, dev, gateway, ping_interval=0.01):
        self.dev = dev
        self.gateway = gateway
        self.ping_interval = ping_interval
        self._ping = None
        self._last_rxpkt = None

    def __enter__(self):
        # A steady ICMP stream is the carrier. RSSI only refreshes when a frame
        # arrives, so without traffic the series goes flat and blind.
        self._ping = subprocess.Popen(
            ["ping", "-i", str(self.ping_interval), "-q", self.gateway],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
        )
        return self

    def __exit__(self, *exc):
        if self._ping:
            self._ping.terminate()
            try:
                self._ping.wait(timeout=2)
            except subprocess.TimeoutExpired:
                self._ping.kill()

    def sample(self):
        """Return (agg, [chains], fresh) or None if the link is unreadable."""
        try:
            out = subprocess.run(
                ["iw", "dev", self.dev, "station", "dump"],
                capture_output=True,
                text=True,
                timeout=1.0,
            ).stdout
        except (subprocess.TimeoutExpired, OSError):
            return None

        m = SIGNAL_RE.search(out)
        if not m:
            return None
        agg = int(m.group(1))
        chains = [int(x) for x in m.group(2).split(",")] if m.group(2) else [agg]

        fresh = True
        mp = RXPKT_RE.search(out)
        if mp:
            rxpkt = int(mp.group(1))
            fresh = self._last_rxpkt is None or rxpkt != self._last_rxpkt
            self._last_rxpkt = rxpkt

        return agg, chains, fresh


# --- feature extraction -----------------------------------------------------


def mad(values):
    """Median absolute deviation - robust to the odd RSSI outlier."""
    if len(values) < 2:
        return 0.0
    med = statistics.median(values)
    return statistics.median([abs(v - med) for v in values])


def motion_energy(window):
    """
    Energy statistic for a window of samples: mean absolute frame-to-frame
    change in dBm, taken over the most responsive antenna.

    Differencing acts as a high-pass filter, so this responds to the rapid
    fluctuation motion causes while ignoring the slow drift from temperature,
    rate adaptation and AGC. That drift is what kills naive RSSI detectors.

    The mean is used rather than a median absolute deviation because RSSI is
    quantised to 1 dBm: a median of integer differences only ever returns an
    integer, which collapses the score to a useless 0-or-1 flag.

    window: list of [agg, ch0, ch1, ...] rows
    """
    if len(window) < 4:
        return 0.0
    n_ch = len(window[0])
    per_chain = []
    for c in range(n_ch):
        series = [row[c] for row in window]
        diffs = [abs(series[i] - series[i - 1]) for i in range(1, len(series))]
        per_chain.append(sum(diffs) / len(diffs))
    # Antennas see partly independent multipath; the strongest response wins so
    # a person sitting in a null on one chain still registers on the other.
    return max(per_chain)


# --- detector ---------------------------------------------------------------


class MotionDetector:
    """
    Hysteresis + debounce over the motion score.

    Debounce matters more than the threshold here. RSSI is quantised and bursty,
    so isolated windows cross any threshold occasionally; requiring the score to
    stay high for several consecutive windows removes almost all of those
    without meaningfully delaying a real detection.
    """

    def __init__(self, baseline_med, baseline_scale, enter=3.0, exit_=None, debounce=3):
        self.baseline_med = baseline_med
        self.baseline_scale = max(baseline_scale, 0.02)  # never divide by ~0
        self.enter = enter
        self.exit = exit_ if exit_ is not None else enter * 0.4
        self.debounce = debounce
        self.state = "IDLE"
        self.last_change = time.time()
        self._above = 0
        self._below = 0
        self._idle_since = time.time()

    def score(self, energy):
        return (energy - self.baseline_med) / self.baseline_scale

    def update(self, energy):
        s = self.score(energy)
        now = time.time()

        if s >= self.enter:
            self._above += 1
            self._below = 0
        elif s <= self.exit:
            self._below += 1
            self._above = 0

        if self.state == "IDLE" and self._above >= self.debounce:
            self.state, self.last_change = "MOTION", now
            self._above = 0
        elif self.state == "MOTION" and self._below >= self.debounce:
            self.state, self.last_change = "IDLE", now
            self._idle_since = now
            self._below = 0

        # Slowly track the quiet baseline while nothing is happening, so the
        # detector survives temperature drift and the AP changing rate.
        if self.state == "IDLE" and now - self._idle_since > 10.0:
            self.baseline_med = 0.995 * self.baseline_med + 0.005 * energy
        return s


# --- commands ---------------------------------------------------------------


def detect_gateway():
    out = subprocess.run(["ip", "route"], capture_output=True, text=True).stdout
    m = re.search(r"default via (\S+)", out)
    return m.group(1) if m else None


def detect_device():
    out = subprocess.run(["iw", "dev"], capture_output=True, text=True).stdout
    m = re.search(r"Interface (\S+)", out)
    return m.group(1) if m else None


def collect(sampler, duration, window_s, rate, on_window=None):
    """Sample for `duration` seconds, yielding motion energy per window."""
    period = 1.0 / rate
    win_n = max(8, int(window_s * rate))
    buf = deque(maxlen=win_n)
    energies = []
    t_end = time.time() + duration
    next_t = time.time()

    while time.time() < t_end:
        s = sampler.sample()
        if s:
            agg, chains, fresh = s
            if fresh:
                buf.append([agg] + chains)
        if len(buf) == win_n:
            e = motion_energy(list(buf))
            energies.append(e)
            if on_window:
                on_window(e, list(buf)[-1])
        next_t += period
        sleep = next_t - time.time()
        if sleep > 0:
            time.sleep(sleep)
        else:
            next_t = time.time()
    return energies


def cmd_calibrate(args):
    gw = args.gateway or detect_gateway()
    dev = args.device or detect_device()
    if not gw or not dev:
        sys.exit("Could not determine device or gateway. Pass --device/--gateway.")

    print(f"Calibrating on {dev} -> {gw}")
    print(f"Keep the room STILL for {args.duration} seconds. Do not move.\n")
    for i in range(3, 0, -1):
        status(f"  starting in {i}...")
        time.sleep(1)
    clear_status()

    with LinkSampler(dev, gw, args.ping_interval) as sampler:
        start = time.time()

        def tick(e, last):
            el = time.time() - start
            bar = "#" * int(40 * el / args.duration)
            status(f"  [{bar:<40}] {el:4.1f}s  energy={e:5.3f}")

        energies = collect(sampler, args.duration, args.window, args.rate, tick)

    clear_status()
    if len(energies) < 10:
        sys.exit("Too few samples. Is the link up and is `ping` reaching the gateway?")

    med = statistics.median(energies)
    scale = mad(energies)
    if scale < 0.02:
        # A very stable link can give an almost constant quiet baseline; keep a
        # floor so the score stays finite.
        scale = 0.02

    ordered = sorted(energies)
    p95 = ordered[int(0.95 * (len(ordered) - 1))]
    p99 = ordered[int(0.99 * (len(ordered) - 1))]
    quiet_max = ordered[-1]

    # Pick the trigger from the observed quiet distribution rather than a fixed
    # z-score. The noisiest quiet window is what a threshold has to clear; a
    # generic "3 sigma" sits below p95 on this hardware and would fire
    # constantly on an empty room.
    recommended = (p99 - med) / scale + 2.0
    recommended = max(3.0, round(recommended, 1))

    cfg = {
        "device": dev,
        "gateway": gw,
        "window": args.window,
        "rate": args.rate,
        "baseline_med": med,
        "baseline_scale": scale,
        "samples": len(energies),
        "p95": p95,
        "p99": p99,
        "quiet_max": quiet_max,
        "recommended_enter": recommended,
        "created": time.strftime("%Y-%m-%d %H:%M:%S"),
    }
    with open(CONFIG_PATH, "w") as f:
        json.dump(cfg, f, indent=2)

    print(f"Baseline written to {CONFIG_PATH}")
    print(f"  windows analysed : {len(energies)}")
    print(f"  quiet energy     : median {med:.3f} dBm/frame, spread {scale:.3f}")
    print(f"  quiet p95 / p99  : {p95:.3f} / {p99:.3f}  (max {quiet_max:.3f})")
    print(f"  trigger threshold: {recommended} (score units above baseline)")
    if p99 > med + 6 * scale:
        print(
            "\n  NOTE: the quiet baseline was itself noisy. If anything was moving\n"
            "  during calibration, redo it - the threshold is only as good as this."
        )
    print(f"\nNow run:  ./wifisense.py monitor")


def cmd_monitor(args):
    if not os.path.exists(CONFIG_PATH):
        sys.exit("No baseline found. Run `./wifisense.py calibrate` first.")
    with open(CONFIG_PATH) as f:
        cfg = json.load(f)

    dev = args.device or cfg["device"]
    gw = args.gateway or cfg["gateway"]
    enter = args.enter if args.enter is not None else cfg.get("recommended_enter", 3.0)
    det = MotionDetector(
        cfg["baseline_med"], cfg["baseline_scale"], enter, args.exit, args.debounce
    )

    print(f"Monitoring {dev} -> {gw}   (baseline from {cfg['created']})")
    print(
        f"  trigger {enter:.1f} / release {det.exit:.1f}, "
        f"{args.debounce} consecutive windows of {cfg['window']}s"
    )
    print("Ctrl-C to stop.\n")

    running = [True]

    def stop(*_):
        running[0] = False

    signal.signal(signal.SIGINT, stop)

    period = 1.0 / cfg["rate"]
    win_n = max(8, int(cfg["window"] * cfg["rate"]))
    buf = deque(maxlen=win_n)
    events = 0
    prev_state = "IDLE"
    t_start = time.time()
    next_t = time.time()

    with LinkSampler(dev, gw, args.ping_interval) as sampler:
        while running[0]:
            s = sampler.sample()
            if s:
                agg, chains, fresh = s
                if fresh:
                    buf.append([agg] + chains)

            if len(buf) == win_n:
                e = motion_energy(list(buf))
                sc = det.update(e)
                if det.state == "MOTION" and prev_state == "IDLE":
                    events += 1
                prev_state = det.state

                last = buf[-1]
                chain_txt = " ".join(f"{c:4d}" for c in last[1:])
                level = max(0.0, min(1.0, sc / (enter * 2)))
                bar = "#" * int(30 * level)
                flag = "** MOTION **" if det.state == "MOTION" else "   idle     "
                status(
                    f"{flag} score {sc:6.2f} [{bar:<30}] "
                    f"rssi {last[0]:4d} chains {chain_txt}  events {events} "
                )

            next_t += period
            sleep = next_t - time.time()
            if sleep > 0:
                time.sleep(sleep)
            else:
                next_t = time.time()

    dur = time.time() - t_start
    print(f"\n\nStopped after {dur:.0f}s. {events} motion event(s) detected.")


def cmd_record(args):
    gw = args.gateway or detect_gateway()
    dev = args.device or detect_device()
    print(f"Recording {dev} -> {gw} for {args.duration}s into {args.outfile}")

    rows = []
    period = 1.0 / args.rate
    t0 = time.time()
    next_t = t0

    with LinkSampler(dev, gw, args.ping_interval) as sampler:
        while time.time() - t0 < args.duration:
            s = sampler.sample()
            if s:
                agg, chains, fresh = s
                if fresh:
                    rows.append([round(time.time() - t0, 4), agg] + chains)
                    if len(rows) % 100 == 0:
                        el = time.time() - t0
                        status(f"  {el:6.1f}s  {len(rows)} samples")
            next_t += period
            sleep = next_t - time.time()
            if sleep > 0:
                time.sleep(sleep)
            else:
                next_t = time.time()

    n_ch = len(rows[0]) - 2 if rows else 0
    with open(args.outfile, "w") as f:
        f.write("t,rssi," + ",".join(f"chain{i}" for i in range(n_ch)) + "\n")
        for r in rows:
            f.write(",".join(str(x) for x in r) + "\n")
    print(f"\nWrote {len(rows)} samples ({len(rows)/args.duration:.1f} Hz effective) to {args.outfile}")


def goertzel(samples, freq, fs):
    """Single-bin DFT magnitude. Cheaper than a full FFT for a narrow band."""
    n = len(samples)
    k = 2.0 * math.cos(2.0 * math.pi * freq / fs)
    s0 = s1 = s2 = 0.0
    for x in samples:
        s0 = x + k * s1 - s2
        s2, s1 = s1, s0
    return math.sqrt(max(0.0, s1 * s1 + s2 * s2 - k * s1 * s2)) / n


def cmd_analyze(args):
    rows = []
    with open(args.infile) as f:
        header = f.readline().strip().split(",")
        for line in f:
            parts = line.strip().split(",")
            if len(parts) >= 2:
                rows.append([float(parts[0])] + [int(x) for x in parts[1:]])
    if len(rows) < 100:
        sys.exit("Not enough samples to analyse.")

    dur = rows[-1][0] - rows[0][0]
    fs = len(rows) / dur
    print(f"{args.infile}: {len(rows)} samples over {dur:.1f}s ({fs:.1f} Hz effective)\n")

    n_ch = len(rows[0]) - 1
    for c in range(n_ch):
        name = header[c + 1] if c + 1 < len(header) else f"col{c}"
        series = [r[c + 1] for r in rows]
        diffs = [abs(series[i] - series[i - 1]) for i in range(1, len(series))]
        print(
            f"{name:>8}: range {min(series)}..{max(series)} dBm  "
            f"sd {statistics.pstdev(series):.2f}  mean|diff| {sum(diffs)/len(diffs):.3f}"
        )

    # Motion energy over time. This is the most useful view in the file: real
    # motion shows up as a smooth, sustained excursion lasting seconds, while
    # noise is isolated single-window spikes. If you cannot see the difference
    # here, no threshold will find it either.
    win = max(8, int(2.0 * fs))
    step = max(1, int(0.5 * fs))
    energies = []
    for i in range(0, len(rows) - win, step):
        w = [r[1:] for r in rows[i : i + win]]
        energies.append((rows[i][0], motion_energy(w)))
    if len(energies) < 4:
        return

    vals = [e for _, e in energies]
    lo, hi = min(vals), max(vals)
    print(
        f"\nmotion energy (2s windows): min {lo:.3f}  median {statistics.median(vals):.3f}  "
        f"max {hi:.3f}"
    )

    print("\ndistribution:")
    bins = 12
    for b in range(bins):
        a = lo + (hi - lo) * b / bins
        z = lo + (hi - lo) * (b + 1) / bins
        n = sum(1 for v in vals if a <= v < z or (b == bins - 1 and v == hi))
        print(f"  {a:5.2f}-{z:5.2f} {'#' * int(50 * n / len(vals)):<50} {n:4d}")

    print(f"\ntime series (each character = {step/fs:.1f}s):")
    ramp = " .:-=+*#@"
    span = hi - lo if hi > lo else 1.0
    line = "".join(ramp[min(len(ramp) - 1, int(len(ramp) * (v - lo) / span))] for v in vals)
    for i in range(0, len(line), 90):
        print("  " + line[i : i + 90])
    print(f"  (low {lo:.2f} '{ramp[0]}' -> high {hi:.2f} '{ramp[-1]}')")

    if not args.breathing:
        return

    # Breathing band. Nearly free to compute, but 1 dBm RSSI quantisation is
    # coarse relative to millimetre chest movement, so treat any peak here with
    # suspicion unless it is clearly isolated above its neighbours.
    print("\nBreathing band (0.1-0.5 Hz = 6-30 breaths/min), aggregate RSSI:")
    series = [float(r[1]) for r in rows]
    mean = statistics.fmean(series)
    centred = [x - mean for x in series]
    best = (0.0, 0.0)
    for bpm in range(6, 31):
        f_hz = bpm / 60.0
        if f_hz >= fs / 2:
            continue
        mag = goertzel(centred, f_hz, fs)
        if mag > best[1]:
            best = (bpm, mag)
        bar = "#" * int(min(40, mag * 200))
        print(f"  {bpm:2d} bpm  {mag:7.4f} {bar}")
    print(f"\n  strongest: {best[0]} bpm (magnitude {best[1]:.4f})")
    print("  Only believe this if it is a clear, isolated peak and you were")
    print("  stationary near the antenna path for the whole recording.")


def main():
    p = argparse.ArgumentParser(
        description="WiFi motion sensing via per-chain RSSI (no root, no CSI).",
        formatter_class=argparse.RawDescriptionHelpFormatter,
    )
    sub = p.add_subparsers(dest="cmd", required=True)

    def common(sp):
        sp.add_argument("--device", help="wireless interface (auto-detected)")
        sp.add_argument("--gateway", help="ping target (default: your gateway)")
        sp.add_argument("--rate", type=float, default=50.0, help="poll rate Hz (default 50)")
        sp.add_argument("--window", type=float, default=2.0, help="window seconds (default 2)")
        sp.add_argument("--ping-interval", type=float, default=0.01, help="carrier interval s")

    c = sub.add_parser("calibrate", help="learn the quiet baseline")
    common(c)
    c.add_argument("--duration", type=float, default=30.0, help="seconds (default 30)")
    c.set_defaults(func=cmd_calibrate)

    m = sub.add_parser("monitor", help="live motion detection")
    common(m)
    m.add_argument("--enter", type=float, help="trigger threshold (default: from calibration)")
    m.add_argument("--exit", dest="exit", type=float, help="release threshold (default 0.4x enter)")
    m.add_argument(
        "--debounce", type=int, default=3, help="consecutive windows required (default 3)"
    )
    m.set_defaults(func=cmd_monitor)

    r = sub.add_parser("record", help="log raw samples to CSV")
    common(r)
    r.add_argument("outfile")
    r.add_argument("--duration", type=float, default=60.0, help="seconds (default 60)")
    r.set_defaults(func=cmd_record)

    a = sub.add_parser("analyze", help="offline analysis of a recording")
    a.add_argument("infile")
    a.add_argument(
        "--breathing",
        action="store_true",
        help="also scan the 0.1-0.5 Hz band (experimental; RSSI is probably too coarse)",
    )
    a.set_defaults(func=cmd_analyze)

    args = p.parse_args()
    args.func(args)


if __name__ == "__main__":
    main()
