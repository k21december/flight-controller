#!/usr/bin/env python3
"""Rev B placement: bulk-move every footprint on the 36 x 36 mm board.

Board origin is the top-left corner; the centre is (18, 18). The ESP32-S3
antenna sits on the top edge. Connectors sit on the left/right edges with
their mouths facing out; USB-C is on the bottom side at the bottom edge.
The IMU, buck and most passives are on the bottom side under the module.
Run from the repo root: python3 hardware/place_revb.py
"""
import pcbnew

PCB = "hardware/kicad/flight-controller.kicad_pcb"

# ref: (x, y, rotation_deg, side)  side F = top, B = bottom
PLACE = {
    # top side
    "U1": (18.0, 13.25, 0, "F"),
    "H1": (2.75, 2.75, 0, "F"), "H2": (33.25, 2.75, 0, "F"),
    "H3": (2.75, 33.25, 0, "F"), "H4": (33.25, 33.25, 0, "F"),
    "J3": (3.45, 13.0, -90, "F"),    # GPS JST-GH, mouth faces left edge
    "J5": (3.53, 23.5, -90, "F"),    # debug JST-SH, mouth faces left edge
    "J4": (32.47, 11.4, 90, "F"),    # ESC JST-SH, mouth faces right edge
    "SW1": (29.9, 19.9, 90, "F"), "SW2": (33.8, 19.9, 90, "F"),
    "J1": (30.5, 25.3, 0, "F"),      # VBAT JST-PH vertical
    "D3": (25.8, 28.0, 0, "F"), "R9": (25.8, 30.0, 0, "F"),
    # bottom side
    "J2": (18.0, 31.6, 180, "B"),    # USB-C, mouth at the bottom edge, pads inboard
    "R1": (13.5, 25.2, 0, "B"), "R3": (16.6, 25.2, 0, "B"),
    "R4": (19.7, 25.2, 0, "B"), "R2": (22.8, 25.2, 0, "B"),
    "D2": (10.5, 30.5, 90, "B"), "D1": (25.5, 30.5, 90, "B"),
    # buck: input cap, IC, inductor, output cap in one tight loop (right side)
    "C1": (22.5, 8.5, 90, "B"), "U4": (24.5, 12.0, 0, "B"),
    "L1": (25.5, 16.5, 0, "B"), "C2": (26.7, 8.5, 90, "B"),
    "R5": (25.5, 20.0, 0, "B"), "R6": (25.5, 21.7, 0, "B"),
    # IMU near the board centre, with its own decoupling
    "U2": (18.0, 19.8, 0, "B"), "C6": (18.0, 22.4, 0, "B"),
    "C11": (21.5, 19.8, 90, "B"), "C7": (14.5, 19.8, 90, "B"),
    "R10": (14.5, 23.2, 0, "B"),
    # ESP32 support: 3V3 decoupling at pin 2, EN RC, IO0 pull-up
    "C4": (10.8, 8.0, 0, "B"), "C5": (14.2, 8.0, 0, "B"),
    "R7": (11.0, 11.5, 0, "B"), "C3": (11.0, 13.3, 0, "B"),
    "R8": (11.0, 15.1, 0, "B"),
    # GPS I2C pull-ups
    "R11": (11.0, 17.2, 0, "B"), "R12": (11.0, 19.0, 0, "B"),
}


def main():
    b = pcbnew.LoadBoard(PCB)
    fps = {f.GetReference(): f for f in b.GetFootprints()}
    missing = set(fps) - set(PLACE)
    assert not missing, f"no placement for {sorted(missing)}"
    for ref, (x, y, rot, side) in PLACE.items():
        f = fps[ref]
        want_back = side == "B"
        if f.IsFlipped() != want_back:
            f.Flip(f.GetPosition(), False)
        f.SetOrientationDegrees(rot)
        f.SetPosition(pcbnew.VECTOR2I(pcbnew.FromMM(x), pcbnew.FromMM(y)))
    # The M3 keepout must not forbid pads, or DRC flags each hole's own NPTH
    # pad as items_not_allowed. Foreign pads near holes are checked instead
    # by check_revb_layout.py (3.5 mm radius).
    for ref in ("H1", "H2", "H3", "H4"):
        for z in fps[ref].Zones():
            z.SetDoNotAllowPads(False)
    b.Save(PCB)
    print(f"placed {len(PLACE)} footprints")


if __name__ == "__main__":
    main()
