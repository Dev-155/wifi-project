# WiFi sensing on hardware you already own

Two tools, no purchases, no root required.

- **`wifisense.py`** — motion detection from per-antenna RSSI on one link. Validated, works.
- **`wifimap.py`** — live spatial map: many links back-projected onto your floor plan. Works, but read the accuracy section before believing it.

Python 3 standard library only. `iw` and `ping` are already on the system.

## Quick start

```sh
./wifisense.py calibrate          # 30s, room still
./wifisense.py monitor            # live motion detection

./wifimap.py devices              # what is on air
./wifimap.py serve --source demo  # see the map with a synthetic walker
./wifimap.py serve --source link  # real, single link, no root
```

Then open <http://127.0.0.1:8765>.

## The hardware, measured not assumed

- **Laptop**: MediaTek MT7921, 2×2, 80 MHz. No CSI — verified by scanning all 29 `mt76` kernel modules for CSI symbols (zero hits) and checking debugfs (no node). No FTM/RTT either.
- **Router**: TP-Link Archer BE230 (BE3600 Wi-Fi 7), Broadcom BCM6764. Four antennas but **2×2 per band** — confirmed from its own beacon, where HT, VHT and HE all cap at 2 streams. Four antennas is two per band, not a four-element array.
- No OpenWrt support and no CSI toolkit exists for BCM6764, so router root would buy a shell, not new radio data.

## Accuracy — the honest numbers

Measured by forward-modelling a target at every grid cell, inverting, and comparing:

| condition | median error | room correct |
|---|---|---|
| noiseless (circular test) | 0.00 m | 100% |
| realistic noise | **2.8–4.3 m** | **36–49%** |

The noiseless row is meaningless — it generates test data with the same model it inverts. **The realistic row is the truth: roughly 3 m error and a coin flip on which room.**

This is geometry, not tuning. Every link shares the laptop as one endpoint, so the lines radiate from a single point and only intersect there. That resolves *direction* reasonably and *distance along a ray* barely. A matched filter beats weighted averaging by about 10 points of room accuracy, which is why it's what ships, but it cannot fix a rank-deficient geometry.

**A second receiver elsewhere in the house would help more than any code change.**

## If more than one thing moves — read this

The reconstruction assumes **one** moving object. With several, the peak lands somewhere in the crowd and corresponds to nothing real.

The dangerous part, measured: a single-source model fits multi-source data *almost as well* — peak fit 0.93 with 20 movers versus 0.95 with one. So there is **no confidence signal that warns you**. The map looks just as crisp and is meaningless. I tried to build that warning and the data says it can't be done this way.

WiFi sensing also cannot distinguish a person from an animal. Nothing can, at this resolution — every commercial system has the same limitation.

**So if you have pets, or more than one person home, use heatmap mode:**

```sh
./wifimap.py serve --source link --average 300
```

This time-averages into an activity map — *which parts of the home see the most disturbance over time*. That question has a real answer no matter how many things are moving. Live single-target mode is only trustworthy in an otherwise empty home.

A related effect works in your favour: each link learns its own baseline, so steady background activity gets absorbed and what you see is *departure from normal*.

## Setting up the floor plan

`floorplan.json` holds room polygons in metres plus one entry per device. Positions marked `"room": "?"` are placeholders — **the map is only as good as these.** Run `./wifimap.py devices` to list what's on air, then set each device's room and rough position. Rough is fine; wrong is not.

The `receiver` entry is where the sensing laptop sits. It's one end of every link, so it matters more than any other position. Central is better.

## Getting more than one link

`--source link` gives a single line on the map — real, but not much of a map. For every device at once you need monitor mode:

```sh
./wifimap.py check     # prints the exact commands
```

It drops your WiFi connection for the session. Note that `mt76` has a known bug where a monitor interface alongside a normal connection captures nothing, so switch the interface over rather than adding a second one. **This path is written but untested here** — it needs a `sudo` this environment couldn't run.

## What the 3D view means

Column height is **motion intensity, not a person's height**. Nothing here measures elevation, and nothing can: two antennas in a line resolve only the cone angle around that line, so azimuth and elevation are mathematically inseparable. Recovering height needs a non-collinear array (an L, a T, a plane). The 3D view is a way of drawing 2D data.

## Limits that are physics, not bugs

- Range resolution is `c/2B`: 1.9 m at your 80 MHz link, 0.94 m even at 160 MHz.
- Two antennas give ~51° of angular blur — about 4 m of smear at 5 m range.
- A motionless person is indistinguishable from furniture.
- The laptop is one end of every link; move it and calibration is void.
- Sensing does not respect walls. No setting confines it to your home — only antenna placement.

## Things I tried that did not work

- **Per-device ping RTT as a multi-link proxy.** The idea: motion near the printer perturbs the router↔printer path, causing retransmissions and an RTT bump, giving zone localization with no root. Tested over 100 s against five devices, correlated across time lags. Best correlations were 0.16–0.33 against a 0.286 significance threshold — and that was the best of 90 comparisons, with inconsistent signs. Noise. RTT is dominated by device power-save and scheduling; MAC-layer retransmissions are largely invisible to ICMP.
- **Median absolute deviation as the motion statistic.** RSSI is quantised to 1 dBm, so a median of integer differences only ever returns an integer and the score collapsed to a useless 0-or-1 flag. Mean absolute difference is what ships.
- **Peak correlation as a multi-mover warning.** Doesn't vary enough to be useful (see above).

## If you want real 3D

A TI IWR6843ISK-ODS mmWave radar (~$230) has 4 GHz of bandwidth and an array built for ceiling mount, and outputs x/y/z/Doppler point clouds at roughly ±10 cm with no training. A ~$10 LD2450 gives 2D x/y for up to three targets. Both measure the dimension WiFi cannot.
