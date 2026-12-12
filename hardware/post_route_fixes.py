#!/usr/bin/env python3
"""DRC fixes applied after hardware/autoroute.py, for the routing committed with it.

The coordinates below match that specific Freerouting result. If you re-route,
rerun DRC and redo these by hand; the script refuses to run if the tracks it
expects are not there.
"""
import os, sys
import pcbnew

PCB = os.path.join(os.path.dirname(os.path.abspath(__file__)), "kicad", "flight-controller.kicad_pcb")
b = pcbnew.LoadBoard(PCB)
mm, V = pcbnew.FromMM, lambda x, y: pcbnew.VECTOR2I(pcbnew.FromMM(x), pcbnew.FromMM(y))
near = lambda p, x, y: abs(pcbnew.ToMM(p)[0] - x) < 1e-3 and abs(pcbnew.ToMM(p)[1] - y) < 1e-3

def track(net, layer, w, *pts):
    for (x1, y1), (x2, y2) in zip(pts, pts[1:]):
        t = pcbnew.PCB_TRACK(b)
        t.SetStart(V(x1, y1)); t.SetEnd(V(x2, y2)); t.SetWidth(mm(w))
        t.SetLayer(layer); t.SetNet(b.FindNet(net)); b.Add(t)

def tracks(net):
    return [t for t in b.GetTracks() if t.GetNetname() == net]

# 1. Freerouting necked IMU_SCK to 0.15 mm next to U2 pad 14, still 0.19 mm from it.
#    Move the IMU_MISO via that boxed it in onto MISO's own corner, then re-run the
#    SCK jog as a 45 deg starting at y=55.4 so it clears pad 14 and the via by >=0.2 mm.
miso_via = [t for t in tracks("IMU_MISO") if t.GetClass() == "PCB_VIA" and near(t.GetPosition(), 36.2946, 55.6875)]
sck = tracks("IMU_SCK")
if len(miso_via) != 1 or len(sck) != 6:
    sys.exit("routing differs from the one these fixes were written for; redo by hand")
# Select everything before mutating: SWIG wrappers return raw pointers after a board edit.
miso_f = [t for t in tracks("IMU_MISO") if t.GetClass() == "PCB_TRACK" and t.GetLayer() == pcbnew.F_Cu and near(t.GetEnd(), 36.2946, 55.6875)]
miso_b = [t for t in tracks("IMU_MISO") if t.GetClass() == "PCB_TRACK" and t.GetLayer() == pcbnew.B_Cu and near(t.GetStart(), 36.2946, 55.6875)]
keep = [t for t in sck if near(t.GetStart(), 35.365, 50.1)]
drop = [t for t in sck if t not in keep]
for t in miso_f + drop:
    b.Remove(t)
for t in miso_b:
    t.SetStart(V(36.635, 55.3471))
miso_via[0].SetPosition(V(36.635, 55.3471))
keep[0].SetEnd(V(35.365, 55.4))
track("IMU_SCK", pcbnew.F_Cu, 0.2, (35.365, 55.4), (36.0, 56.035), (36.0, 56.6875))

# 2. U2 (ICM-42688-P LGA, 0.5 mm pitch) GND pads 2/3/6/7 sit between signal pads where the
#    pour can't reach. Tie all GND pads together with a 0.25 mm strap under the body on the
#    midline between pad rows (~0.47 mm from every other pad); pads 9-11 reach the pour/vias.
u2 = {p.GetNumber(): pcbnew.ToMM(p.GetPosition()) for p in b.FindFootprintByReference("U2").Pads()}
ym = (u2["2"][1] + u2["3"][1]) / 2
track("GND", pcbnew.F_Cu, 0.25, u2["2"], u2["3"])
track("GND", pcbnew.F_Cu, 0.25, u2["9"], u2["11"])
track("GND", pcbnew.F_Cu, 0.25, (u2["2"][0], ym), (u2["9"][0], ym))
for n in ("6", "7"):
    track("GND", pcbnew.F_Cu, 0.25, u2[n], (u2[n][0], ym))

# 3. starved_thermal: the F.Cu pour's 0.5 mm gap / 0.5 mm spokes only land one spoke on these
#    small GND pads. Use a solid connection instead: lower ground impedance for the buck (U4)
#    and decoupling caps; at 0603 size the tombstoning risk is small (flagged in DESIGN_REVIEW).
for ref, pads in (("U4", ("1", "4")), ("C5", ("2",)), ("C10", ("2",))):
    for p in b.FindFootprintByReference(ref).Pads():
        if p.GetNumber() in pads and p.GetNetname() == "GND":
            p.SetLocalZoneConnection(pcbnew.ZONE_CONNECTION_FULL)

# 4. silk_overlap / silk_over_copper: move these reference designators to the first spot
#    around their footprint that is clear of pads, other silk and the board edge.
def silk_obstacles(skip):
    boxes = []
    for f in b.GetFootprints():
        boxes += [p.GetBoundingBox() for p in f.Pads() if p.IsOnLayer(pcbnew.F_Cu)]
        boxes += [g.GetBoundingBox() for g in f.GraphicalItems() if g.GetLayer() == pcbnew.F_SilkS]
        boxes += [t.GetBoundingBox() for t in (f.Reference(), f.Value())
                  if t is not skip and t.IsVisible() and t.GetLayer() == pcbnew.F_SilkS]
    for bx in boxes:
        bx.Inflate(mm(0.15))  # mask expansion + silk-to-pad margin
    return boxes

edge = b.GetBoardEdgesBoundingBox(); edge.Inflate(-mm(0.5))
for ref in ("L2", "R4", "R6", "R11", "D2", "C8", "R7"):
    f = b.FindFootprintByReference(ref); txt = f.Reference()
    body = f.GetBoundingBox(False); obstacles = silk_obstacles(txt)
    cx, cy = body.GetCenter().x, body.GetCenter().y
    for ang in (0, 90):
        txt.SetTextAngleDegrees(ang)
        tb = txt.GetBoundingBox(); hw, hh = tb.GetWidth() // 2, tb.GetHeight() // 2
        gap = mm(0.2)
        spots = [(cx, body.GetTop() - hh - gap), (cx, body.GetBottom() + hh + gap),
                 (body.GetLeft() - hw - gap, cy), (body.GetRight() + hw + gap, cy)]
        for x, y in spots:
            txt.SetPosition(pcbnew.VECTOR2I(int(x), int(y)))
            tb = txt.GetBoundingBox()
            if edge.Contains(tb) and not any(tb.Intersects(o) for o in obstacles):
                break
        else:
            continue
        break
    else:
        sys.exit(f"no clear silk spot for {ref}")

pcbnew.ZONE_FILLER(b).Fill(b.Zones())
pcbnew.SaveBoard(PCB, b)
print("fixes applied")
