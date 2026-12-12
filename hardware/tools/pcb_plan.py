"""Placement model and grid router for the rev A.1 flight-controller PCB.

This script never reads or writes the .kicad_pcb. It holds a model of the
footprints (pad geometry copied from get_footprint_pads / get_footprint_bounds
of the kicad-pcb MCP server), the placement, and the 61 GND vias left from
revision A that the MCP tools cannot delete. It checks the placement, routes
the nets on a 0.1 mm grid, and writes the add_trace / add_via calls to
plan.json. Those calls are then applied to the board with the MCP tools, and
KiCad's own DRC is the final judge.

    python3 hardware/tools/pcb_plan.py check   # placement conflicts only
    python3 hardware/tools/pcb_plan.py route   # route, write hardware/tools/plan.json
"""
import heapq, json, math, re, sys
from pathlib import Path
import numpy as np

HERE = Path(__file__).resolve().parent
NETFILE = HERE.parent / "kicad" / "flight-controller.net"
W, H = 84.0, 124.0
CLR = 0.2          # copper clearance (board rule and net classes)
EDGE = 0.3         # copper to edge rule
MARGIN = 0.03      # grid rounding margin

# ---------------------------------------------------------------- library
def two(off, w, h, cx, cy):
    return dict(pads=[("1", -off, 0, w, h, None), ("2", off, 0, w, h, None)], court=(-cx, -cy, cx, cy))

LIB = {
    "R0603": two(0.825, 0.8, 0.95, 1.48, 0.73),
    "C0603": two(0.775, 0.9, 0.95, 1.48, 0.73),
    "LED0603": two(0.7875, 0.875, 0.95, 1.48, 0.73),
    "C0805": two(0.95, 1.0, 1.45, 1.7, 0.98),
    "L0805": two(1.0625, 0.875, 1.2, 1.75, 0.85),
    "SMA": two(2.0, 2.5, 1.8, 3.5, 1.75),
    "MAPI": two(1.185, 0.98, 3.7, 2.3, 2.3),
    "MSOP8": dict(pads=[(str(i + 1), -2.1125, -0.975 + 0.65 * i, 1.625, 0.4, None) for i in range(4)]
                  + [(str(8 - i), 2.1125, -0.975 + 0.65 * i, 1.625, 0.4, None) for i in range(4)],
                  court=(-3.18, -1.75, 3.18, 1.75)),
    # fc:ICM-42688-P_LGA-14_3x2.5mm_P0.5mm (lands narrowed to 0.28 mm, see DESIGN_REVIEW.md)
    "LGA14": dict(pads=[("1", -1.1625, -0.75, .625, .28, None), ("2", -1.1625, -0.25, .625, .28, None),
                        ("3", -1.1625, 0.25, .625, .28, None), ("4", -1.1625, 0.75, .625, .28, None),
                        ("5", -0.5, 0.9125, .28, .625, None), ("6", 0, 0.9125, .28, .625, None),
                        ("7", 0.5, 0.9125, .28, .625, None), ("8", 1.1625, 0.75, .625, .28, None),
                        ("9", 1.1625, 0.25, .625, .28, None), ("10", 1.1625, -0.25, .625, .28, None),
                        ("11", 1.1625, -0.75, .625, .28, None), ("12", 0.5, -0.9125, .28, .625, None),
                        ("13", 0, -0.9125, .28, .625, None), ("14", -0.5, -0.9125, .28, .625, None)],
                  court=(-1.75, -1.5, 1.75, 1.5)),
    "NEO": dict(pads=[(str(i + 1), -6, y, 1.8, 0.8, None) for i, y in enumerate([-7, -5.9, -4.8, -3.7, -2.6, -1.5, -0.4, 2.6, 3.7, 4.8, 5.9, 7])]
                + [(str(i + 13), 6, y, 1.8, 0.8, None) for i, y in enumerate([7, 5.9, 4.8, 3.7, 2.6, -0.4, -1.5, -2.6, -3.7, -4.8, -5.9, -7])],
                court=(-7.15, -8.25, 7.15, 8.25)),
    "WROOM": dict(pads=[(str(k + 1), -8.75, -5.26 + 1.27 * k, 1.5, 0.9, None) for k in range(14)]
                  + [(str(k + 15), -6.985 + 1.27 * k, 12.5, 0.9, 1.5, None) for k in range(12)]
                  + [(str(k + 27), 8.75, 11.25 - 1.27 * k, 1.5, 0.9, None) for k in range(14)]
                  + [("41", -1.5, 2.46, 3.9, 3.9, None)]
                  + [("41", x, y, 0.6, 0.6, 0.3) for x, y in [(-2.9, 1.76), (-2.9, 3.16), (-2.2, 1.06), (-2.2, 2.46), (-2.2, 3.86), (-1.5, 1.76),
                                                              (-1.5, 3.16), (-0.8, 1.06), (-0.8, 2.46), (-0.8, 3.86), (-0.1, 1.76), (-0.1, 3.16)]],
                  # body courtyard only; the antenna part of the courtyard is covered by the keepouts below
                  court=(-9.75, -12.95, 9.75, 13.45)),
    "USBC": dict(pads=[(n, x, -4.045, w, 1.45, None) for n, x, w in
                       [("A1", -3.25, .6), ("A4", -2.45, .6), ("A5", -1.25, .3), ("A6", -.25, .3), ("A7", .25, .3), ("A8", 1.25, .3),
                        ("A9", 2.45, .6), ("A12", 3.25, .6), ("B5", 1.75, .3), ("B6", .75, .3), ("B7", -.75, .3), ("B8", -1.75, .3)]]
                 + [("S1", x, y, 1.0, h, 0.6) for x, y, h in [(-4.32, -3.13, 2.1), (-4.32, 1.05, 1.6), (4.32, -3.13, 2.1), (4.32, 1.05, 1.6)]]
                 + [("NPTH", x, -2.6, .65, .65, .65) for x in (-2.89, 2.89)],
                 court=(-5.32, -5.27, 5.32, 4.15)),
    "UFL": dict(pads=[("1", -1.05, 0, 1.05, 1.0, None), ("2", .475, -1.475, 2.2, 1.05, None), ("2", .475, 1.475, 2.2, 1.05, None)],
                court=(-2.02, -2.5, 2.28, 2.5)),
    "JST2": dict(pads=[("1", 0, 0, 1.2, 1.75, 0.75), ("2", 2, 0, 1.2, 1.75, 0.75)], court=(-2.45, -2.2, 4.45, 3.3)),
    "HDR3": dict(pads=[(str(i + 1), 0, 2.54 * i, 1.7, 1.7, 1.0) for i in range(3)], court=(-1.77, -1.77, 1.77, 6.85)),
    "HDR4": dict(pads=[(str(i + 1), 0, 2.54 * i, 1.7, 1.7, 1.0) for i in range(4)], court=(-1.77, -1.77, 1.77, 9.39)),
    "SW6": dict(pads=[("1", 0, 0, 2, 2, 1.1), ("1", 6.5, 0, 2, 2, 1.1), ("2", 0, 4.5, 2, 2, 1.1), ("2", 6.5, 4.5, 2, 2, 1.1)],
                court=(-1.5, -1.5, 8, 6)),
}
TYPE = {**{r: "R0603" for r in "R1 R2 R3 R4 R5 R6 R7 R8 R9 R10 R11 R12 R13".split()},
        **{c: "C0603" for c in "C3 C5 C6 C8 C10 C11".split()}, **{c: "C0805" for c in "C1 C2 C4 C7 C9".split()},
        "D1": "SMA", "D2": "SMA", "D3": "LED0603", "L1": "MAPI", "L2": "L0805", "U1": "WROOM", "U2": "LGA14",
        "U3": "NEO", "U4": "MSOP8", "J1": "JST2", "J2": "USBC", "J3": "UFL", "J4": "HDR3", "J5": "HDR3", "J6": "HDR3",
        "J7": "HDR3", "J8": "HDR4", "SW1": "SW6", "SW2": "SW6"}

# ---------------------------------------------------------------- placement (x, y, rotation)
PLACE = {
    "U1": (36, 37.6, 0),
    # ESP32 3V3 decoupling at pin 2, EN RC + reset switch at the upper left
    "C5": (23.6, 33.3, 180), "C4": (20.2, 33.3, 180),
    "R7": (15.6, 33.3, 180), "C3": (15.6, 36.5, 0), "SW1": (3.5, 30.5, 0),
    # status LED
    "R9": (19.5, 44.5, 180), "D3": (16.4, 44.5, 0),
    # IMU under the module, at the board centre, far from the buck
    "U2": (36, 57.6, 0), "C6": (39.4, 58.35, 0), "C11": (35.5, 60.75, 270), "C7": (41.2, 61.0, 270), "R10": (39.6, 55.6, 0),
    # boot button, debug header on the right
    "SW2": (66, 46, 0), "R8": (56, 50.2, 0), "J8": (78, 30, 0),
    # GNSS on the right, RF pin toward the edge, U.FL beside it; C8/C9 at its 3V3 pins
    "U3": (66, 68, 180), "L2": (74.6, 63.4, 90), "C10": (77.0, 65.9, 0), "J3": (79.2, 62.2, 0),
    "R12": (76.0, 68.5, 180), "R11": (76.0, 74.0, 180), "R13": (76.0, 76.0, 180),
    "C8": (56.5, 72.8, 180), "C9": (56.5, 75.5, 180),
    # power: battery + USB diode-OR into the buck at the lower right, >45 mm from the IMU
    "U4": (68, 101.3, 0), "C1": (63.4, 101.0, 90), "L1": (74.2, 100.975, 0), "C2": (75.385, 105.0, 270),
    "R6": (70.1, 105.0, 270), "R5": (72.4, 104.2, 180),
    "D2": (57.5, 99.0, 180), "D1": (57.5, 103.5, 180),
    "J1": (55.5, 117.5, 0),
    # USB-C at the bottom edge
    "J2": (38, 119.8, 0), "R4": (36.0, 110.6, 90), "R3": (39.5, 110.6, 90), "R1": (34.0, 111.2, 90), "R2": (42.5, 111.2, 90),
    # motor headers (moved 2 mm down so the old GND vias sit beside pin 1 instead of in its hole)
    "J4": (8, 114, 0), "J5": (16, 114, 0), "J6": (66, 114, 0), "J7": (74, 114, 0),
}
HOLES = [(6, 8), (78, 8), (6, 100), (78, 96)]          # M2 mounting holes, 2.2 mm NPTH
STRAY = [(38.5, 43.76), (44.75, 107.955), (50.121296, 35.915654), (66, 112), (42.55, 86), (36.133817, 65.894217), (37.179211, 59.948895),
         (69.561899, 77.177784), (39.2, 44.46), (33.6, 114), (30.491144, 62.754592), (74, 112), (58, 55.625), (54, 55.449999),
         (69.041266, 94.21481), (44.375, 62), (10.375, 60), (53.379552, 105.304526), (53.874735, 113.427887), (27.2625, 78),
         (39.9, 43.76), (78.175, 86), (8, 112), (78.96545, 88.997976), (35.1625, 64.45), (78, 100), (38.5, 45.16), (19.612499, 70),
         (37.007729, 47.250074), (16, 112), (78.96545, 83.002023), (12, 70.1), (34.736997, 44.53581), (48, 59.449999),
         (32.549999, 86), (53.615661, 107.931245), (52.252142, 106.707718), (35.73219, 44.590118), (54.4381, 94.822215),
         (29.193054, 35.503482), (52.775, 78), (19.815507, 81.410735), (40, 101.575), (34, 65.1125), (38.875294, 47.426705),
         (18.5, 68.5), (37.8, 44.46), (36.018165, 46.338827), (39.849392, 46.759199), (12, 82.1), (42.125264, 113.427887),
         (52.95, 86), (39.2, 43.06), (38.5, 44.46), (56, 90.8), (37.508855, 61.245407), (43.246786, 106.084077),
         (30.491144, 61.245407), (44, 101.575), (48, 83.575), (42.384338, 107.931245)]   # all GND, 0.8/0.4
# copper keepouts: antenna (existing zone + the strip to the top edge added in phase 4) and the module's own antenna keepout
KEEPOUT = [(15.975, 14.225, 64.025, 29.2), (12.0, 0.0, 62.0, 24.85), (12.0, 0.0, 60.0, 31.5)]


def netmap():
    t = NETFILE.read_text()
    m = {}
    for name, body in re.findall(r'\(net \(code "?\d+"?\) \(name "([^"]+)"\)(.*?)(?=\(net \(code|\Z)', t, re.S):
        for r, p in re.findall(r'\(ref "([^"]+)"\) \(pin "([^"]+)"', body):
            m[(r, p)] = name
    return m


def xf(x, y, rot, lx, ly):
    a = math.radians(rot)
    return x + lx * math.cos(a) + ly * math.sin(a), y - lx * math.sin(a) + ly * math.cos(a)


def pads():
    nm = netmap()
    out = []
    for ref, (x, y, r) in PLACE.items():
        for num, lx, ly, w, h, drill in LIB[TYPE[ref]]["pads"]:
            px, py = xf(x, y, r, lx, ly)
            if r % 180:
                w, h = h, w
            net = nm.get((ref, num), "GND" if ref == "J2" and num == "S1" else ("GND" if (ref, num) == ("U1", "41") else None))
            out.append(dict(ref=ref, num=num, x=round(px, 4), y=round(py, 4), w=w, h=h, drill=drill, net=net))
    return out


def court(ref):
    x, y, r = PLACE[ref]
    x0, y0, x1, y1 = LIB[TYPE[ref]]["court"]
    pts = [xf(x, y, r, a, b) for a in (x0, x1) for b in (y0, y1)]
    return min(p[0] for p in pts), min(p[1] for p in pts), max(p[0] for p in pts), max(p[1] for p in pts)


def rect_pt(p, qx, qy):
    dx = max(abs(qx - p["x"]) - p["w"] / 2, 0)
    dy = max(abs(qy - p["y"]) - p["h"] / 2, 0)
    return math.hypot(dx, dy)


def check():
    P = pads()
    bad = []
    for p in P:
        for vx, vy in STRAY:
            d = rect_pt(p, vx, vy)
            if p["net"] != "GND" and d < 0.4 + CLR + 0.05:
                bad.append(f"{p['ref']}.{p['num']} ({p['net']}) {d - 0.4:.2f} mm from stray via {vx:.2f},{vy:.2f}")
            if p["drill"] and math.hypot(p["x"] - vx, p["y"] - vy) < p["drill"] / 2 + 0.2 + 0.3:
                bad.append(f"{p['ref']}.{p['num']} hole too close to stray via {vx:.2f},{vy:.2f}")
        for hx, hy in HOLES:
            if rect_pt(p, hx, hy) < 1.1 + 0.3:
                bad.append(f"{p['ref']}.{p['num']} near mounting hole {hx},{hy}")
        if min(p["x"] - p["w"] / 2, p["y"] - p["h"] / 2, W - p["x"] - p["w"] / 2, H - p["y"] - p["h"] / 2) < EDGE + 0.1:
            bad.append(f"{p['ref']}.{p['num']} too close to the board edge")
        for k in KEEPOUT:
            if p["ref"] != "U1" and k[0] - p["w"] / 2 < p["x"] < k[2] + p["w"] / 2 and k[1] - p["h"] / 2 < p["y"] < k[3] + p["h"] / 2:
                bad.append(f"{p['ref']}.{p['num']} inside keepout")
    refs = list(PLACE)
    for i, a in enumerate(refs):
        A = court(a)
        for b in refs[i + 1:]:
            B = court(b)
            if A[0] < B[2] and B[0] < A[2] and A[1] < B[3] and B[1] < A[3]:
                bad.append(f"courtyard {a} / {b}")
        for hx, hy in HOLES:
            if A[0] < hx + 2.45 and hx - 2.45 < A[2] and A[1] < hy + 2.45 and hy - 2.45 < A[3]:
                bad.append(f"courtyard {a} / hole {hx},{hy}")
    return bad



# ---------------------------------------------------------------- hand-placed copper
# Layout-critical connections are specified by hand: the buck hot loop and
# feedback, the IMU decoupling stubs (0.5 mm pitch lands) and the GNSS RF path.
# (x1, y1, x2, y2, width, layer, net)
MANUAL = [
    # buck input loop: C1 sits 2 mm from VIN/PGND, both returns on the same side of U4
    (63.4, 101.95, 64.2, 101.3, 0.6, "F.Cu", "VIN_BUCK"), (64.2, 101.3, 65.8875, 101.3, 0.6, "F.Cu", "VIN_BUCK"),
    (63.4, 100.05, 64.5, 100.05, 0.6, "F.Cu", "GND"), (64.5, 100.05, 65.8875, 100.325, 0.4, "F.Cu", "GND"),
    (63.4, 100.05, 63.4, 98.9, 0.6, "F.Cu", "GND"), (65.8875, 102.275, 65.0, 103.3, 0.4, "F.Cu", "GND"),
    # diode-OR into C1
    (59.5, 99.0, 61.4, 100.9, 0.8, "F.Cu", "VIN_BUCK"), (61.4, 100.9, 61.4, 101.95, 0.8, "F.Cu", "VIN_BUCK"),
    (61.4, 101.95, 63.4, 101.95, 0.8, "F.Cu", "VIN_BUCK"), (59.5, 103.5, 61.4, 101.95, 0.8, "F.Cu", "VIN_BUCK"),
    (55.5, 117.5, 55.5, 103.5, 0.8, "F.Cu", "VBAT"),
    # switch node: 0.4 mm between the MSOP pins, 0.8 mm beyond, 3 mm long
    (70.1125, 100.975, 71.9, 100.975, 0.4, "F.Cu", "SW"), (71.9, 100.975, 73.015, 100.975, 0.8, "F.Cu", "SW"),
    # VOS sense and output cap
    (70.1125, 101.625, 71.4, 101.625, 0.4, "F.Cu", "+3V3"), (71.4, 101.625, 71.4, 103.25, 0.4, "F.Cu", "+3V3"),
    (71.4, 103.25, 74.6, 103.25, 0.4, "F.Cu", "+3V3"), (74.6, 103.25, 75.385, 104.05, 0.4, "F.Cu", "+3V3"),
    (75.385, 102.825, 75.385, 104.05, 0.8, "F.Cu", "+3V3"), (73.225, 104.2, 73.225, 103.25, 0.3, "F.Cu", "+3V3"),
    # feedback divider right under FB
    (70.1125, 102.275, 70.1, 104.175, 0.25, "F.Cu", "FB"), (70.1, 104.175, 71.575, 104.2, 0.25, "F.Cu", "FB"),
    (70.1, 105.825, 70.1, 107.0, 0.4, "F.Cu", "GND"), (75.385, 105.95, 75.385, 107.2, 0.6, "F.Cu", "GND"),
    # IMU: each supply land gets its own 100 nF within 1.5 mm
    (35.5, 58.5125, 35.5, 59.975, 0.25, "F.Cu", "+3V3"), (37.1625, 58.35, 38.625, 58.35, 0.25, "F.Cu", "+3V3"),
    # GNSS RF: pin 11 -> bias inductor tap -> U.FL, 6 mm, no vias
    (72.0, 62.1, 74.6, 62.3375, 0.6, "F.Cu", "GPS_RF"), (74.6, 62.3375, 78.15, 62.2, 0.6, "F.Cu", "GPS_RF"),
    (72.0, 64.3, 74.6, 64.4625, 0.4, "F.Cu", "VCC_RF"), (74.6, 64.4625, 76.225, 65.9, 0.4, "F.Cu", "VCC_RF"),
    (72.0, 63.2, 73.4, 63.2, 0.4, "F.Cu", "GND"),
    # USB-C fan-out (J2 at 38, 119.8): D- pads B7/A7 joined under the pad row, D+ pads A6/B6 joined above it,
    # CC1/CC2 leave outside the pair, each VBUS pad drops to a via so CC can cross above it
    (37.25, 115.755, 37.25, 117.0, 0.2, "F.Cu", "USB_DM"), (38.25, 115.755, 38.25, 117.0, 0.2, "F.Cu", "USB_DM"),
    (37.25, 117.0, 38.25, 117.0, 0.2, "F.Cu", "USB_DM"), (37.25, 115.755, 37.25, 112.2, 0.2, "F.Cu", "USB_DM"),
    (37.25, 112.2, 36.0, 111.425, 0.2, "F.Cu", "USB_DM"),
    (37.75, 115.755, 37.75, 114.6, 0.2, "F.Cu", "USB_DP"), (38.75, 115.755, 38.75, 114.6, 0.2, "F.Cu", "USB_DP"),
    (37.75, 114.6, 38.75, 114.6, 0.2, "F.Cu", "USB_DP"), (38.75, 114.6, 38.75, 112.2, 0.2, "F.Cu", "USB_DP"),
    (38.75, 112.2, 39.5, 111.425, 0.2, "F.Cu", "USB_DP"),
    (36.75, 115.755, 36.75, 113.1, 0.2, "F.Cu", "USB_CC1"), (36.75, 113.1, 34.0, 113.1, 0.2, "F.Cu", "USB_CC1"),
    (34.0, 113.1, 34.0, 112.025, 0.2, "F.Cu", "USB_CC1"),
    (39.75, 115.755, 39.75, 112.6, 0.2, "F.Cu", "USB_CC2"), (39.75, 112.6, 42.5, 112.6, 0.2, "F.Cu", "USB_CC2"),
    (42.5, 112.6, 42.5, 112.025, 0.2, "F.Cu", "USB_CC2"),
    (35.55, 115.755, 35.55, 114.2, 0.5, "F.Cu", "VBUS"), (40.45, 115.755, 40.45, 114.6, 0.5, "F.Cu", "VBUS"),
    (40.45, 114.6, 40.75, 114.0, 0.5, "F.Cu", "VBUS"),
]
MANUAL_VIAS = [(35.55, 114.2, "VBUS"), (40.75, 114.0, "VBUS"), (65.0, 103.3, "GND"), (63.4, 98.9, "GND"), (70.1, 107.0, "GND"), (75.385, 107.2, "GND"), (73.4, 63.2, "GND")]

WIDTH = {"VBAT": 0.8, "VBUS": 0.8, "VIN_BUCK": 0.8, "+3V3": 0.5}
SIG_W, PWR_VIA, SIG_VIA = 0.2, (0.8, 0.4), (0.7, 0.3)
G = 0.1
NX, NY = int(W / G) + 1, int(H / G) + 1
CELL_M = 0.03          # grid margin; verify() then checks the real geometry of every segment and via
B_COST, VIA_COST = 2.5, 30


def seg_dist(px, py, x1, y1, x2, y2):
    dx, dy = x2 - x1, y2 - y1
    L = dx * dx + dy * dy
    t = np.clip(((px - x1) * dx + (py - y1) * dy) / L, 0, 1) if L else 0 * px
    return np.hypot(px - (x1 + t * dx), py - (y1 + t * dy))


class Board:
    def __init__(self):
        self.obj = []      # (kind, layers, net, geom)
        self.holes = []    # (x, y, r)
        for p in pads():
            lay = (0, 1) if p["drill"] else (0,)
            if p["net"] is not None or p["drill"]:
                self.obj.append(("rect", lay, p["net"] or "", (p["x"], p["y"], p["w"], p["h"])))
            elif p["num"] != "NPTH":
                self.obj.append(("rect", lay, "", (p["x"], p["y"], p["w"], p["h"])))
            if p["drill"]:
                self.holes.append((p["x"], p["y"], p["drill"] / 2))
        for x, y in STRAY:
            self.add_via(x, y, "GND", PWR_VIA)
        for x, y in HOLES:
            self.holes.append((x, y, 1.1))
            self.obj.append(("circ", (0, 1), "", (x, y, 1.1 + 0.25 - CLR)))   # NPTH: 0.25 hole clearance
        self.segs, self.vias = [], []
        for s_ in MANUAL:
            self.add_seg(*s_)
        for x, y, n in MANUAL_VIAS:
            self.add_via(x, y, n, PWR_VIA, out=True)
        self.yy, self.xx = np.mgrid[0:NY, 0:NX] * G

    def add_seg(self, x1, y1, x2, y2, w, layer, net, out=True):
        self.obj.append(("seg", (0 if layer == "F.Cu" else 1,), net, (x1, y1, x2, y2, w)))
        if out:
            self.segs.append((round(x1, 3), round(y1, 3), round(x2, 3), round(y2, 3), w, layer, net))

    def add_via(self, x, y, net, size, out=False):
        self.obj.append(("circ", (0, 1), net, (x, y, size[0] / 2)))
        self.holes.append((x, y, size[1] / 2))
        if out:
            self.vias.append((round(x, 3), round(y, 3), size[0], size[1], net))

    def stamp(self, arr, kind, geom, d):
        if kind == "rect":
            x, y, w, h = geom; ex, ey = w / 2 + d, h / 2 + d
        elif kind == "circ":
            x, y, r = geom; ex = ey = r + d
        else:
            x1, y1, x2, y2, w = geom; x, y = (x1 + x2) / 2, (y1 + y2) / 2
            ex = abs(x2 - x1) / 2 + w / 2 + d; ey = abs(y2 - y1) / 2 + w / 2 + d
        i0, i1 = max(int((y - ey) / G) - 1, 0), min(int((y + ey) / G) + 2, NY)
        j0, j1 = max(int((x - ex) / G) - 1, 0), min(int((x + ex) / G) + 2, NX)
        if i0 >= i1 or j0 >= j1:
            return
        X, Y = self.xx[i0:i1, j0:j1], self.yy[i0:i1, j0:j1]
        if kind == "rect":
            m = np.hypot(np.maximum(abs(X - x) - w / 2, 0), np.maximum(abs(Y - y) - h / 2, 0)) <= d
        elif kind == "circ":
            m = np.hypot(X - x, Y - y) <= r + d
        else:
            m = seg_dist(X, Y, x1, y1, x2, y2) <= w / 2 + d
        arr[i0:i1, j0:j1] |= m

    def blocked(self, net, half):
        d = half + CLR + CELL_M
        B = np.zeros((2, NY, NX), bool)
        for kind, lay, n, geom in self.obj:
            if n != net or n == "":
                for l in lay:
                    self.stamp(B[l], kind, geom, d)
        e = int(math.ceil((half + EDGE + CELL_M) / G))
        B[:, :e, :] = B[:, -e:, :] = B[:, :, :e] = B[:, :, -e:] = True
        for x0, y0, x1, y1 in KEEPOUT:
            dd = half + CELL_M
            B[:, max(int((y0 - dd) / G), 0):int((y1 + dd) / G) + 1, max(int((x0 - dd) / G), 0):int((x1 + dd) / G) + 1] = True
        return B

    def via_ok(self, net, size):
        B = self.blocked(net, size[0] / 2)
        V = B[0] | B[1]
        for x, y, r in self.holes:
            self.stamp(V, "circ", (x, y, r), size[1] / 2 + 0.25 + CELL_M)
        for kind, lay, n, geom in self.obj:   # no via-in-pad
            if kind == "rect" and lay == (0,):
                self.stamp(V, kind, geom, size[0] / 2 + 0.05)
        return V


def islands(board, net):
    """Group the net's pads and hand-placed segments into already-connected islands of grid cells."""
    items = []
    for kind, lay, n, geom in board.obj:
        if n != net:
            continue
        if kind == "rect":
            x, y, w, h = geom
            cells = [(l, i, j) for l in lay for i in range(int((y - h / 2) / G) + 1, int((y + h / 2) / G) + 1)
                     for j in range(int((x - w / 2) / G) + 1, int((x + w / 2) / G) + 1)
                     if abs(i * G - y) <= h / 2 - 0.02 and abs(j * G - x) <= w / 2 - 0.02]
            if not cells:
                cells = [(l, round(y / G), round(x / G)) for l in lay]
            items.append(("rect", geom, cells, (x, y)))
        elif kind == "seg":
            m = np.zeros((NY, NX), bool)
            board.stamp(m, kind, geom, -0.02)
            items.append(("seg", geom, [(lay[0], i, j) for i, j in zip(*np.nonzero(m))], None))
        elif kind == "circ":
            m = np.zeros((NY, NX), bool)
            board.stamp(m, kind, geom, -0.02)
            items.append(("via", geom, [(l, i, j) for l in (0, 1) for i, j in zip(*np.nonzero(m))], None))
    par = list(range(len(items)))
    def find(a):
        while par[a] != a:
            par[a] = par[par[a]]; a = par[a]
        return a
    owner = {}
    for a, it in enumerate(items):           # touching = same or 8-neighbour cell on the same layer
        for l, i, j in it[2]:
            for di in (-1, 0, 1):
                for dj in (-1, 0, 1):
                    b = owner.get((l, i + di, j + dj))
                    if b is not None:
                        par[find(a)] = find(b)
        for c in it[2]:
            owner[c] = a
    groups = {}
    for a, it in enumerate(items):
        g = groups.setdefault(find(a), dict(cells=set(), centers=[]))
        g["cells"] |= set(it[2])
        if it[3]:
            g["centers"].append(it[3])
    return list(groups.values())


def astar(free, vfree, sources, targets, box):
    i0, i1, j0, j1 = box
    tgt = set(targets)
    tc = [(i, j) for _, i, j in targets]
    ti = sum(i for i, _ in tc) / len(tc); tj = sum(j for _, j in tc) / len(tc)
    rad = max(math.hypot(i - ti, j - tj) for i, j in tc)
    def h(i, j):
        return max(math.hypot(i - ti, j - tj) - rad, 0)
    best = {}
    heap = []
    for s_ in sources:
        best[s_] = 0.0
        heapq.heappush(heap, (h(s_[1], s_[2]), 0.0, s_, None))
    prev = {}
    steps = [(-1, 0, 1), (1, 0, 1), (0, -1, 1), (0, 1, 1), (-1, -1, 1.4142), (-1, 1, 1.4142), (1, -1, 1.4142), (1, 1, 1.4142)]
    while heap:
        f, g, node, par_ = heapq.heappop(heap)
        if g > best.get(node, 1e18):
            continue
        prev[node] = par_
        if node in tgt:
            path = [node]
            while prev[path[-1]] is not None:
                path.append(prev[path[-1]])
            return path[::-1]
        l, i, j = node
        mult = 1 if l == 0 else B_COST
        for di, dj, c in steps:
            a, b = i + di, j + dj
            if i0 <= a < i1 and j0 <= b < j1 and free[l][a][b]:
                if di and dj and not (free[l][i][b] and free[l][a][j]):
                    continue
                n2 = (l, a, b); g2 = g + c * mult
                if g2 < best.get(n2, 1e18):
                    best[n2] = g2
                    heapq.heappush(heap, (g2 + h(a, b), g2, n2, node))
        if vfree[i][j]:
            n2 = (1 - l, i, j); g2 = g + VIA_COST
            if g2 < best.get(n2, 1e18):
                best[n2] = g2
                heapq.heappush(heap, (g2 + h(i, j), g2, n2, node))
    return None


def clear_line(free, l, a, b):
    (i1, j1), (i2, j2) = a, b
    k = max(int(math.hypot(i2 - i1, j2 - j1) * 2), 1)
    return all(free[l][round(i1 + (i2 - i1) * t / k)][round(j1 + (j2 - j1) * t / k)] for t in range(k + 1))


def simplify(free, l, pts):
    out = [pts[0]]; k = 0
    while k < len(pts) - 1:
        m = len(pts) - 1
        while m > k + 1 and not clear_line(free, l, pts[k], pts[m]):
            m -= 1
        out.append(pts[m]); k = m
    return out


def route_net(board, net, log):
    for w in sorted({WIDTH.get(net, SIG_W), 0.5, 0.3, SIG_W}, reverse=True):
        if w > WIDTH.get(net, SIG_W):
            continue
        if route_net_w(board, net, w, log):
            return True
    return False


def route_net_w(board, net, w, log):
    via = PWR_VIA if net in WIDTH else SIG_VIA
    B = board.blocked(net, w / 2)
    V = board.via_ok(net, via)
    free = [[[not v for v in row] for row in B[l].tolist()] for l in (0, 1)]
    vfree = [[not v for v in row] for row in V.tolist()]
    groups = islands(board, net)
    for g in groups:                 # own copper is always enterable
        for l, i, j in g["cells"]:
            if 0 <= i < NY and 0 <= j < NX:
                free[l][i][j] = True
    if len(groups) < 2:
        return True
    tree = groups[0]; rest = groups[1:]
    ok = True
    while rest:
        def gd(g):
            return min(math.hypot(a[1] - b[1], a[2] - b[2]) for a in list(g["cells"])[::7] + list(g["cells"])[:1]
                       for b in list(tree["cells"])[::7] + list(tree["cells"])[:1])
        rest.sort(key=gd)
        tgt = rest.pop(0)
        path = None
        for pad_mm in (8, 25, 200):
            cs = list(tree["cells"]) + list(tgt["cells"])
            pi = int(pad_mm / G)
            box = (max(min(c[1] for c in cs) - pi, 0), min(max(c[1] for c in cs) + pi, NY),
                   max(min(c[2] for c in cs) - pi, 0), min(max(c[2] for c in cs) + pi, NX))
            path = astar(free, vfree, list(tree["cells"]), list(tgt["cells"]), box)
            if path:
                break
        if not path:
            log.append(f"{net} @w={w}: could not reach island at {sorted(tgt['cells'])[0]}")
            return False   # caller retries the remaining connections narrower
        # split into layer runs, simplify, emit
        runs, cur = [], [path[0]]
        for n in path[1:]:
            if n[0] != cur[-1][0]:
                runs.append(cur); cur = [n]
            else:
                cur.append(n)
        runs.append(cur)
        newcells = set(path)
        for r_i, run in enumerate(runs):
            l = run[0][0]
            pts = simplify(free, l, [(i, j) for _, i, j in run])
            for (ia, ja), (ib, jb) in zip(pts, pts[1:]):
                board.add_seg(ja * G, ia * G, jb * G, ib * G, w, ("F.Cu", "B.Cu")[l], net)
            if r_i:
                _, i, j = run[0]
                board.add_via(j * G, i * G, net, via, out=True)
        tree = dict(cells=tree["cells"] | tgt["cells"] | newcells, centers=tree["centers"])
        # re-free own new copper for following connections
    return ok


ORDER = ["VIN_BUCK", "VBAT", "VBUS", "GPS_TP", "GPS_RST", "GPS_DSEL", "GPS_SAFE",
         "LED", "LED_A", "IMU_INT", "IMU_CS", "IMU_MOSI", "IMU_SCK", "IMU_MISO", "EN", "IO0", "DBG_TX", "DBG_RX",
         "+3V3", "USB_DM_MCU", "USB_DP_MCU", "GPS_TX", "GPS_RX", "M1", "M2", "M3", "M4"]


def dist_obj(kind, geom, x, y):
    """distance from point to the copper outline of an object"""
    if kind == "rect":
        cx, cy, w, h = geom
        return math.hypot(max(abs(x - cx) - w / 2, 0), max(abs(y - cy) - h / 2, 0))
    if kind == "circ":
        return math.hypot(x - geom[0], y - geom[1]) - geom[2]
    x1, y1, x2, y2, w = geom
    return float(seg_dist(np.array(x), np.array(y), x1, y1, x2, y2)) - w / 2


def verify(board):
    """Exact clearance check of the planned copper (segments sampled every 0.02 mm)."""
    bad = []
    mine = [("seg", (0 if s_[5] == "F.Cu" else 1,), s_[6], s_[:5]) for s_ in board.segs] + \
           [("circ", (0, 1), v[4], (v[0], v[1], v[2] / 2)) for v in board.vias]
    for kind, lay, net, geom in mine:
        if kind == "seg":
            x1, y1, x2, y2, w = geom
            k = max(int(math.hypot(x2 - x1, y2 - y1) / 0.02), 1)
            pts = [(x1 + (x2 - x1) * t / k, y1 + (y2 - y1) * t / k) for t in range(k + 1)]; half = w / 2
        else:
            pts = [(geom[0], geom[1])]; half = geom[2]
        worst = (9, None)
        for okind, olay, onet, ogeom in board.obj:
            if onet == net and onet != "" or not set(lay) & set(olay) or ogeom is geom:
                continue
            ox, oy = ogeom[0], ogeom[1]
            if min(abs(px - ox) for px, _ in pts[:: max(len(pts) // 8, 1)] + pts[-1:]) > 15 and okind != "seg":
                continue
            d = min(dist_obj(okind, ogeom, px, py) for px, py in pts) - half
            if d < worst[0]:
                worst = (d, (okind, onet, ogeom))
        for px, py in pts:
            if min(px, py, W - px, H - py) - half < EDGE:
                bad.append(f"{net} {kind} at {px:.2f},{py:.2f} too close to edge")
                break
        if worst[0] < CLR - 0.001:
            bad.append(f"{net} {kind} {tuple(round(v, 2) for v in geom)}: {worst[0]:.3f} mm to {worst[1][0]} {worst[1][1]} {tuple(round(v, 2) for v in worst[1][2])}")
    return bad


def route(order=ORDER):
    import time
    board = Board(); log = []
    for net in order:
        t = time.time()
        ok = route_net(board, net, log)
        print(f"{net:12s} {'ok' if ok else 'FAIL'} {time.time() - t:5.1f}s", flush=True)
    print("\n".join(log))
    out = HERE / "plan.json"
    out.write_text(json.dumps(dict(segments=board.segs, vias=board.vias), indent=0))
    print(f"{len(board.segs)} segments, {len(board.vias)} vias -> {out}")
    v = verify(board)
    print("verify:", "\n".join(v) or "clean")
    return board


if __name__ == "__main__":
    if sys.argv[1:] == ["check"]:
        b = check()
        print("\n".join(b) or "placement OK")
    elif sys.argv[1:2] == ["route"]:
        route(sys.argv[2:] or ORDER)
