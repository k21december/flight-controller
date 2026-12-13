#!/usr/bin/env python3
"""Post-route steps after hardware/autoroute.py, for the Rev B routing committed with it.

Freerouting's result passed KiCad DRC with 0 errors and 0 unconnected as-is, so no track is
changed here. This adds the GND pours (once; skipped if they exist), then clears the
silk_overlap / silk_over_copper warnings: reference
designators sitting on pads or on each other. A fab clips silk off pads, so those labels
would print broken. For each flagged reference this moves it to the first clear spot
around its footprint (0 then 90 deg, 1.0 mm then 0.8 mm text, 0.8 mm being the board's
minimum text height). If nothing is clear the reference is hidden on silk; it stays on the
fab layer and in the pick-and-place file, so assembly is not affected.

Usage: python3 hardware/post_route_fixes.py <drc.json>   (kicad-cli pcb drc --format json)
Refuses to run unless the board holds the routing it was written for (574 track/via items,
50 vias), so it can't be applied to an unrouted or re-routed board by accident.
"""
import json, os, re, sys
import pcbnew

PCB = os.path.join(os.path.dirname(os.path.abspath(__file__)), "kicad", "flight-controller.kicad_pcb")
b = pcbnew.LoadBoard(PCB)
mm = pcbnew.FromMM

items = list(b.GetTracks())
if len(items) != 574 or sum(t.GetClass() == "PCB_VIA" for t in items) != 50:
    sys.exit("routing differs from the one these fixes were written for; re-check DRC and redo")

drc = json.load(open(sys.argv[1]))
refs = sorted({m for v in drc["violations"] if v["type"].startswith("silk")
               for i in v["items"] for m in re.findall(r"Reference field of (\S+)", i["description"])})

def obstacles(skip, silk):
    cu = pcbnew.F_Cu if silk == pcbnew.F_SilkS else pcbnew.B_Cu
    boxes = []
    for f in b.GetFootprints():
        boxes += [p.GetBoundingBox() for p in f.Pads() if p.IsOnLayer(cu)]
        boxes += [g.GetBoundingBox() for g in f.GraphicalItems() if g.GetLayer() == silk]
        boxes += [t.GetBoundingBox() for t in (f.Reference(), f.Value())
                  if t is not skip and t.IsVisible() and t.GetLayer() == silk]
    for bx in boxes:
        bx.Inflate(mm(0.15))  # mask expansion + silk-to-pad margin
    return boxes

def place(f):
    txt = f.Reference(); body = f.GetBoundingBox(False)
    obs = obstacles(txt, txt.GetLayer()); cx, cy = body.GetCenter().x, body.GetCenter().y
    for size in (1.0, 0.8):
        txt.SetTextSize(pcbnew.VECTOR2I(mm(size), mm(size))); txt.SetTextThickness(mm(size * 0.15))
        for ang in (0, 90):
            txt.SetTextAngleDegrees(ang)
            tb = txt.GetBoundingBox(); hw, hh, gap = tb.GetWidth() // 2, tb.GetHeight() // 2, mm(0.2)
            for x, y in ((cx, body.GetTop() - hh - gap), (cx, body.GetBottom() + hh + gap),
                         (body.GetLeft() - hw - gap, cy), (body.GetRight() + hw + gap, cy)):
                txt.SetPosition(pcbnew.VECTOR2I(int(x), int(y)))
                tb = txt.GetBoundingBox()
                if edge.Contains(tb) and not any(tb.Intersects(o) for o in obs):
                    return "moved"
    txt.SetVisible(False)
    return "hidden"

edge = b.GetBoardEdgesBoundingBox(); edge.Inflate(-mm(0.3))

# GND pour on both layers (Rev A had them; the Rev B placement board lost them). Freerouting
# already tied every GND pad with tracks, so the pours add a low-impedance return path under the
# IMU and buck rather than making connections. All pads join solid: with thermal reliefs, the
# spokes on J1 pad 2 and the USB-C shell landed in small pour islands (3 starved_thermal errors),
# and a 36 mm, 1 oz board has too little copper to make hand-soldering a solid joint hard.
if not any(z.GetNetname() == "GND" for z in b.Zones()):
    for layer in (pcbnew.F_Cu, pcbnew.B_Cu):
        z = pcbnew.ZONE(b); z.SetLayer(layer); z.SetNet(b.FindNet("GND"))
        z.SetPadConnection(pcbnew.ZONE_CONNECTION_FULL)
        z.SetLocalClearance(mm(0.2)); z.SetMinThickness(mm(0.2))
        ol = z.Outline(); ol.NewOutline()
        for x, y in ((0, 0), (36, 0), (36, 36), (0, 36)):
            ol.Append(mm(x), mm(y))
        b.Add(z)
    pcbnew.ZONE_FILLER(b).Fill(b.Zones())
    print("GND pours added on F.Cu and B.Cu")

for ref in refs:
    print(ref, place(b.FindFootprintByReference(ref)))
pcbnew.SaveBoard(PCB, b)
