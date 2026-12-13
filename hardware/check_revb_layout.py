#!/usr/bin/env python3
"""Rev B board-geometry assertions (pcbnew). Used by check_revb_layout.sh.

  python3 hardware/check_revb_layout.py board  <file.kicad_pcb>
  python3 hardware/check_revb_layout.py drc    <drc.json>
  python3 hardware/check_revb_layout.py selftest <file.kicad_pcb>
"""
import re
import shutil
import sys
import tempfile

MAX_MM = 36.0
HALF_PITCH = 15.25          # 30.5 mm stack pattern
HOLE_TOL = 0.05
KEEPOUT_R = 3.5          # copper keepout radius around each M3 hole
DRILL_MIN, DRILL_MAX = 3.0, 3.4
BANNED = re.compile(r"NEO|ublox|U\.FL", re.I)
BAD_DRC = {"courtyards_overlap", "items_not_allowed", "hole_clearance",
           "copper_edge_clearance"}


def check_board(path):
    """Return a list of failure strings (empty list = pass)."""
    import pcbnew
    mm = pcbnew.ToMM
    b = pcbnew.LoadBoard(path)
    fails = []

    # Outline geometry, not GetBoardEdgesBoundingBox(): that one adds the
    # 0.05 mm Edge.Cuts line width and would report 36.05 for a 36.0 board.
    outline = pcbnew.SHAPE_POLY_SET()
    if not b.GetBoardPolygonOutlines(outline):
        fails.append("Edge.Cuts is not a single closed outline")
    edge = outline.BBox()
    w, h = mm(edge.GetWidth()), mm(edge.GetHeight())
    if w > MAX_MM + 1e-6 or h > MAX_MM + 1e-6:
        fails.append(f"Edge.Cuts bbox {w:.3f} x {h:.3f} mm exceeds {MAX_MM}")
    cx, cy = mm(edge.GetCenter().x), mm(edge.GetCenter().y)

    holes = []
    for f in b.GetFootprints():
        for p in f.Pads():
            d = mm(p.GetDrillSize().x)
            if DRILL_MIN <= d <= DRILL_MAX:
                holes.append((f.GetReference(), mm(p.GetPosition().x) - cx,
                              mm(p.GetPosition().y) - cy))
    if len(holes) != 4:
        fails.append(f"expected 4 holes of {DRILL_MIN}-{DRILL_MAX} mm drill, found {len(holes)}")
    want = {(sx, sy) for sx in (-1, 1) for sy in (-1, 1)}
    for ref, dx, dy in holes:
        quad = (1 if dx > 0 else -1, 1 if dy > 0 else -1)
        if abs(abs(dx) - HALF_PITCH) > HOLE_TOL or abs(abs(dy) - HALF_PITCH) > HOLE_TOL:
            fails.append(f"hole {ref} at centre{dx:+.3f},{dy:+.3f} mm, want +/-{HALF_PITCH}")
        want.discard(quad)
    if len(holes) == 4 and want:
        fails.append(f"holes do not cover all four quadrants (missing {sorted(want)})")

    # Copper keepout r >= 3.5 mm around each hole: no other footprint's
    # copper pad may come that close (pad edge, not centre).
    for f in b.GetFootprints():
        for p in f.Pads():
            if not p.IsOnCopperLayer() or p.GetAttribute() == pcbnew.PAD_ATTRIB_NPTH:
                continue
            for ref, dx, dy in holes:
                hx, hy = cx + dx, cy + dy
                shape = p.GetEffectivePolygon(pcbnew.F_Cu if p.IsOnLayer(pcbnew.F_Cu) else pcbnew.B_Cu)
                d = mm(shape.Distance(pcbnew.VECTOR2I(pcbnew.FromMM(hx), pcbnew.FromMM(hy))))
                if d < KEEPOUT_R - 1e-3:
                    fails.append(f"pad {f.GetReference()}.{p.GetNumber()} is {d:.2f} mm from hole {ref} centre (< {KEEPOUT_R})")

    ex0, ey0 = edge.GetLeft(), edge.GetTop()
    ex1, ey1 = edge.GetRight(), edge.GetBottom()
    gh_ok = False
    for f in b.GetFootprints():
        ref = f.GetReference()
        f.BuildCourtyardCaches()   # GetCourtyard() is empty until built
        for layer in (pcbnew.F_CrtYd, pcbnew.B_CrtYd):
            poly = f.GetCourtyard(layer)
            if poly.OutlineCount() == 0:
                continue
            c = poly.BBox()
            if c.GetLeft() < ex0 or c.GetTop() < ey0 or c.GetRight() > ex1 or c.GetBottom() > ey1:
                fails.append(f"{ref} courtyard outside the board outline")
        fpid = f.GetFPIDAsString()
        if BANNED.search(f.GetValue()) or BANNED.search(fpid):
            fails.append(f"{ref} is a GPS/RF part that must be off-board ({f.GetValue()}, {fpid})")
        if "JST_GH" in fpid and "1x06" in fpid:
            nets = {p.GetNetname() for p in f.Pads()}
            if "+3V3" in nets and "GND" in nets and sum("GPS" in n for n in nets) >= 2:
                gh_ok = True
    if not gh_ok:
        fails.append("no JST-GH 6-pin footprint carrying +3V3, GND and two GPS nets")
    return fails


def check_drc(json_path):
    import json
    d = json.load(open(json_path))
    fails = []
    parity = d.get("schematic_parity", [])
    if parity:
        fails.append(f"schematic parity: {len(parity)} issue(s): "
                     + "; ".join(v["description"] for v in parity[:5]))
    for v in d.get("violations", []):
        if v["type"] in BAD_DRC:
            items = ", ".join(i["description"] for i in v.get("items", []))
            fails.append(f"DRC {v['type']}: {items}")
    return fails


def selftest(path):
    """A board with H1 moved 1 mm must fail check_board."""
    import pcbnew
    with tempfile.TemporaryDirectory() as tmp:
        bad = f"{tmp}/moved.kicad_pcb"
        shutil.copy(path, bad)
        b = pcbnew.LoadBoard(bad)
        f = next(f for f in b.GetFootprints() if f.GetReference() == "H1")
        f.Move(pcbnew.VECTOR2I(pcbnew.FromMM(1.0), 0))
        b.Save(bad)
        fails = check_board(bad)
    if not any("hole H1" in s for s in fails):
        return ["self-test: moving H1 by 1 mm was NOT detected"]
    print("self-test: moved hole detected ->", fails[0])
    return []


def main():
    mode, path = sys.argv[1], sys.argv[2]
    fails = {"board": check_board, "drc": check_drc, "selftest": selftest}[mode](path)
    for s in fails:
        print("FAIL:", s)
    if fails:
        sys.exit(1)
    print(f"{mode}: OK")


if __name__ == "__main__":
    main()
