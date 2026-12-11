#!/usr/bin/env python3
# WARNING: generated revision A only. Do NOT re-run: it would overwrite the reviewed KiCad edits (KiCad files are the source of truth).
"""Place and route the flight-controller PCB from the schematic netlist.

KiCad 9 stores coordinates in nanometres. The router is a grid search on the
top copper layer, with the bottom layer reserved for a ground plane. GND pads
get a short track and a via into that plane.
"""

from __future__ import annotations

import heapq
import math
import os
from pathlib import Path

import pcbnew

ROOT = Path(__file__).resolve().parents[2]
KICAD = ROOT / "hardware" / "kicad"
FP_ROOT = Path("/usr/share/kicad/footprints")
NETLIST = KICAD / "flight-controller.net"
BOARD_PATH = KICAD / "flight-controller.kicad_pcb"

BOARD_W = 84.0
BOARD_H = 124.0
CELL = 0.5
CLEARANCE = 0.2
SIG_W = 0.25
PWR_W = 0.45
VIA_D = 0.8
VIA_DRILL = 0.4

# x, y, rotation degrees. The ESP32-S3 module antenna courtyard points toward -Y.
PLACE = {
    "U1": (40.0, 42.0, 0),
    "U2": (34.0, 62.0, 0),
    "C6": (42.0, 62.0, 0),
    "C7": (48.0, 62.0, 90),
    "R10": (26.0, 62.0, 90),
    "C4": (54.0, 58.0, 90),
    "C5": (58.0, 58.0, 90),
    "D3": (22.0, 70.0, 0),
    "R9": (22.0, 76.0, 90),
    "SW1": (12.0, 64.0, 0),
    "SW2": (12.0, 76.0, 0),
    "R7": (12.0, 56.0, 90),
    "C3": (8.0, 60.0, 0),
    "R8": (8.0, 86.0, 90),
    "U4": (30.0, 78.0, 0),
    "L1": (40.0, 78.0, 0),
    "C1": (30.0, 86.0, 0),
    "C2": (40.0, 86.0, 0),
    "R5": (48.0, 78.0, 90),
    "R6": (48.0, 86.0, 90),
    "D1": (20.0, 90.0, 0),
    "D2": (20.0, 98.0, 0),
    "U3": (62.0, 86.0, 0),
    "C8": (52.0, 78.0, 0),
    "C9": (52.0, 86.0, 0),
    "R11": (62.0, 72.0, 90),
    "R12": (68.0, 72.0, 90),
    "R13": (74.0, 72.0, 90),
    "C10": (74.0, 86.0, 0),
    "L2": (74.0, 92.0, 90),
    "J3": (78.0, 86.0, 0),
    "J1": (30.0, 114.0, 0),
    "J2": (48.0, 112.0, 0),
    "R1": (40.0, 104.0, 90),
    "R2": (44.0, 104.0, 90),
    "R3": (56.0, 104.0, 0),
    "R4": (62.0, 104.0, 0),
    "J4": (8.0, 112.0, 0),
    "J5": (16.0, 112.0, 0),
    "J6": (66.0, 112.0, 0),
    "J7": (74.0, 112.0, 0),
    "J8": (78.0, 100.0, 90),
}


def parse_sexpr(text: str):
    text = text.strip()

    def rec(i: int):
        assert text[i] == "("
        i += 1
        while text[i].isspace():
            i += 1
        start = i
        while text[i] not in " \t\r\n()":
            i += 1
        node = [text[start:i]]
        while True:
            while text[i].isspace():
                i += 1
            if text[i] == ")":
                return node, i + 1
            if text[i] == "(":
                child, i = rec(i)
                node.append(child)
            elif text[i] == '"':
                j = text.find('"', i + 1)
                node.append(text[i + 1 : j])
                i = j + 1
            else:
                j = i
                while text[j] not in " \t\r\n()":
                    j += 1
                node.append(text[i:j])
                i = j

    tree, _ = rec(0)
    return tree


def children(node, name):
    return [c for c in node[1:] if isinstance(c, list) and c and c[0] == name]


def atom(node, name, default=None):
    for c in node[1:]:
        if isinstance(c, list) and c and c[0] == name and len(c) > 1:
            return c[1]
    return default


def load_netlist(path: Path):
    tree = parse_sexpr(path.read_text())
    comps = {}
    for comp in children(children(tree, "components")[0], "comp"):
        ref = atom(comp, "ref")
        comps[ref] = {
            "value": atom(comp, "value", ""),
            "footprint": atom(comp, "footprint", ""),
        }
    nets = {}
    for net in children(children(tree, "nets")[0], "net"):
        name = atom(net, "name")
        nodes = []
        for node in children(net, "node"):
            nodes.append((atom(node, "ref"), str(atom(node, "pin"))))
        nets[name] = nodes
    return comps, nets


def mm(v: float) -> int:
    return int(pcbnew.FromMM(v))


def vec(x: float, y: float):
    return pcbnew.VECTOR2I(mm(x), mm(y))


def add_edge(board):
    corners = [(0, 0), (BOARD_W, 0), (BOARD_W, BOARD_H), (0, BOARD_H)]
    for (x1, y1), (x2, y2) in zip(corners, corners[1:] + corners[:1]):
        shape = pcbnew.PCB_SHAPE(board)
        shape.SetShape(pcbnew.SHAPE_T_SEGMENT)
        shape.SetLayer(pcbnew.Edge_Cuts)
        shape.SetStart(vec(x1, y1))
        shape.SetEnd(vec(x2, y2))
        shape.SetWidth(mm(0.1))
        board.Add(shape)


def load_footprint(lib_name: str):
    lib, name = lib_name.split(":", 1)
    return pcbnew.FootprintLoad(str(FP_ROOT / f"{lib}.pretty"), name)


class Grid:
    def __init__(self):
        self.nx = int(BOARD_W / CELL) + 1
        self.ny = int(BOARD_H / CELL) + 1
        self.blocked = [bytearray(self.nx * self.ny) for _ in range(2)]

    def idx(self, gx, gy):
        return gy * self.nx + gx

    def inside(self, gx, gy):
        return 0 <= gx < self.nx and 0 <= gy < self.ny

    def mark_rect(self, layer, x0, y0, x1, y1):
        gx0 = max(0, int(math.floor(min(x0, x1) / CELL)))
        gx1 = min(self.nx - 1, int(math.ceil(max(x0, x1) / CELL)))
        gy0 = max(0, int(math.floor(min(y0, y1) / CELL)))
        gy1 = min(self.ny - 1, int(math.ceil(max(y0, y1) / CELL)))
        for gy in range(gy0, gy1 + 1):
            row = gy * self.nx
            for gx in range(gx0, gx1 + 1):
                self.blocked[layer][row + gx] = 1

    def mark_disk(self, layer, x, y, radius):
        self.mark_rect(layer, x - radius, y - radius, x + radius, y + radius)

    def free(self, layer, gx, gy):
        return self.inside(gx, gy) and self.blocked[layer][self.idx(gx, gy)] == 0


def gxy(x, y):
    return int(round(x / CELL)), int(round(y / CELL))


def xy_of(gx, gy):
    return gx * CELL, gy * CELL


def route(grid: Grid, start, goal, allow_bottom: bool):
    sx, sy = gxy(*start)
    gx, gy = gxy(*goal)
    if not grid.inside(sx, sy) or not grid.inside(gx, gy):
        return None
    # Landing cells are always usable.
    start_state = (0, sx, sy)
    goal_g = (gx, gy)
    heap = [(0, 0, start_state)]
    came = {start_state: None}
    cost = {start_state: 0}
    seen = 0
    while heap:
        _, _, cur = heapq.heappop(heap)
        layer, x, y = cur
        if (x, y) == goal_g and layer == 0:
            path = [cur]
            while came[path[-1]] is not None:
                path.append(came[path[-1]])
            path.reverse()
            return path
        seen += 1
        if seen > 200000:
            return None
        base = cost[cur]
        steps = [(1, 0), (-1, 0), (0, 1), (0, -1)]
        for dx, dy in steps:
            nx, ny = x + dx, y + dy
            if not grid.free(layer, nx, ny) and (nx, ny) != goal_g:
                continue
            if (nx, ny) == goal_g and layer != 0:
                continue
            nxt = (layer, nx, ny)
            new = base + (1 if layer == 0 else 3)
            if new < cost.get(nxt, 1e18):
                cost[nxt] = new
                came[nxt] = cur
                h = abs(nx - gx) + abs(ny - gy)
                heapq.heappush(heap, (new + h, id(nxt), nxt))
        if allow_bottom:
            other = 1 - layer
            if grid.free(other, x, y) or (x, y) == goal_g:
                nxt = (other, x, y)
                new = base + 8
                if new < cost.get(nxt, 1e18):
                    cost[nxt] = new
                    came[nxt] = cur
                    h = abs(x - gx) + abs(y - gy)
                    heapq.heappush(heap, (new + h, id(nxt), nxt))
    return None


def add_track(board, net, layer, x1, y1, x2, y2, width):
    if abs(x1 - x2) < 1e-6 and abs(y1 - y2) < 1e-6:
        return
    track = pcbnew.PCB_TRACK(board)
    track.SetStart(vec(x1, y1))
    track.SetEnd(vec(x2, y2))
    track.SetWidth(mm(width))
    track.SetLayer(layer)
    track.SetNet(net)
    board.Add(track)


def add_via(board, net, x, y):
    via = pcbnew.PCB_VIA(board)
    via.SetPosition(vec(x, y))
    via.SetWidth(mm(VIA_D))
    via.SetDrill(mm(VIA_DRILL))
    via.SetViaType(pcbnew.VIATYPE_THROUGH)
    via.SetNet(net)
    board.Add(via)


def paint_path(board, grid: Grid, net, path, width):
    if not path:
        return
    # Collapse collinear runs on one layer.
    points = [(layer, *xy_of(x, y)) for layer, x, y in path]
    run = [points[0]]
    for i in range(1, len(points)):
        run.append(points[i])
        if len(run) >= 3:
            a, b, c = run[-3], run[-2], run[-1]
            same = a[0] == b[0] == c[0]
            colin = abs((b[1] - a[1]) * (c[2] - a[2]) - (b[2] - a[2]) * (c[1] - a[1])) < 1e-6
            if same and colin:
                run.pop(-2)
    layer_id = {0: pcbnew.F_Cu, 1: pcbnew.B_Cu}
    for a, b in zip(run, run[1:]):
        if a[0] != b[0]:
            add_via(board, net, a[1], a[2])
            grid.mark_disk(0, a[1], a[2], VIA_D / 2 + CLEARANCE)
            grid.mark_disk(1, a[1], a[2], VIA_D / 2 + CLEARANCE)
        else:
            add_track(board, net, layer_id[a[0]], a[1], a[2], b[1], b[2], width)
            inflate = width / 2 + CLEARANCE
            grid.mark_rect(a[0], min(a[1], b[1]) - inflate, min(a[2], b[2]) - inflate,
                           max(a[1], b[1]) + inflate, max(a[2], b[2]) + inflate)


def pad_mm(pad):
    pos = pad.GetPosition()
    return pcbnew.ToMM(pos.x), pcbnew.ToMM(pos.y)


def bbox_mm(item):
    bb = item.GetBoundingBox()
    return (pcbnew.ToMM(bb.GetLeft()), pcbnew.ToMM(bb.GetTop()),
            pcbnew.ToMM(bb.GetRight()), pcbnew.ToMM(bb.GetBottom()))


def main():
    comps, nets = load_netlist(NETLIST)
    board = pcbnew.BOARD()
    ds = board.GetDesignSettings()
    ds.SetCopperLayerCount(2)
    ds.m_MinClearance = mm(CLEARANCE)
    ds.m_TrackMinWidth = mm(0.2)
    ds.m_ViasMinSize = mm(0.7)
    ds.m_ViasMinDrill = mm(0.2)
    ds.m_MinThroughDrill = mm(0.2)
    ds.m_CopperEdgeClearance = mm(0.3)
    default = ds.m_NetSettings.GetDefaultNetclass()
    default.SetClearance(mm(CLEARANCE))
    default.SetTrackWidth(mm(SIG_W))
    default.SetViaDiameter(mm(VIA_D))
    default.SetViaDrill(mm(VIA_DRILL))

    # Net code 0 is the unconnected net.
    code = 1
    for name in sorted(nets):
        item = pcbnew.NETINFO_ITEM(board, name, code)
        board.Add(item)
        code += 1

    footprints = {}
    for ref, info in comps.items():
        if ref not in PLACE:
            raise SystemExit(f"no placement for {ref}")
        fp = load_footprint(info["footprint"])
        x, y, rot = PLACE[ref]
        fp.SetPosition(vec(x, y))
        if rot:
            fp.SetOrientation(pcbnew.EDA_ANGLE(rot, pcbnew.DEGREES_T))
        fp.SetReference(ref)
        fp.SetValue(info["value"])
        fp.Reference().SetVisible(True)
        fp.Value().SetVisible(False)
        board.Add(fp)
        footprints[ref] = fp

    for name, nodes in nets.items():
        net = board.FindNet(name)
        for ref, pin in nodes:
            fp = footprints[ref]
            for pad in fp.Pads():
                if pad.GetNumber() == pin:
                    pad.SetNet(net)

    # Mounting holes sit outside the module courtyard.
    for hx, hy in ((6, 8), (78, 8), (6, 100), (78, 96)):
        hole = pcbnew.FootprintLoad(str(FP_ROOT / "MountingHole.pretty"), "MountingHole_2.2mm_M2")
        hole.SetPosition(vec(hx, hy))
        hole.SetReference(f"H{hx}")
        hole.Reference().SetVisible(False)
        hole.Value().SetVisible(False)
        board.Add(hole)

    add_edge(board)
    title = pcbnew.PCB_TEXT(board)
    title.SetText("NEW DESIGN")
    title.SetLayer(pcbnew.F_SilkS)
    title.SetPosition(vec(40, 8))
    title.SetTextSize(vec(1.4, 1.4))
    title.SetTextThickness(mm(0.2))
    board.Add(title)
    ant = pcbnew.PCB_TEXT(board)
    ant.SetText("ANTENNA KEEPOUT")
    ant.SetLayer(pcbnew.F_SilkS)
    ant.SetPosition(vec(40, 16))
    ant.SetTextSize(vec(1.0, 1.0))
    ant.SetTextThickness(mm(0.15))
    board.Add(ant)

    # Courtyard overlap report, using the footprint courtyard bounding boxes.
    boxes = []
    for ref, fp in footprints.items():
        minx = miny = 1e9
        maxx = maxy = -1e9
        count = 0
        for item in fp.GraphicalItems():
            if item.GetLayer() != pcbnew.F_CrtYd:
                continue
            l, t, r, b = bbox_mm(item)
            minx, miny, maxx, maxy = min(minx, l), min(miny, t), max(maxx, r), max(maxy, b)
            count += 1
        if count:
            boxes.append((ref, minx, miny, maxx, maxy))
    print("courtyard overlaps:")
    overlaps = 0
    for i, a in enumerate(boxes):
        for b in boxes[i + 1 :]:
            if a[1] < b[3] and b[1] < a[3] and a[2] < b[4] and b[2] < a[4]:
                print(f"  {a[0]} vs {b[0]}")
                overlaps += 1
    print(f"  total {overlaps}")

    grid = Grid()
    # Keep copper out of the module antenna keepout: courtyard below the body.
    u1 = footprints["U1"]
    body_bottom = None
    crt_bottom = None
    crt_left = crt_right = None
    for item in u1.GraphicalItems():
        l, t, r, b = bbox_mm(item)
        if item.GetLayer() == pcbnew.F_Fab:
            body_bottom = t if body_bottom is None else min(body_bottom, t)
        if item.GetLayer() == pcbnew.F_CrtYd:
            crt_bottom = t if crt_bottom is None else min(crt_bottom, t)
            crt_left = l if crt_left is None else min(crt_left, l)
            crt_right = r if crt_right is None else max(crt_right, r)
    # KiCad Y in ToMM follows the board. The smaller Y is the antenna end.
    if crt_bottom is not None and body_bottom is not None:
        y0, y1 = sorted((crt_bottom, body_bottom))
        grid.mark_rect(0, crt_left, y0, crt_right, y1)
        grid.mark_rect(1, crt_left, y0, crt_right, y1)
        keep = pcbnew.ZONE(board)
        keep.SetIsRuleArea(True)
        keep.SetDoNotAllowCopperPour(True)
        keep.SetLayerSet(pcbnew.LSET.AllCuMask())
        outline = keep.Outline()
        outline.NewOutline()
        for x, y in ((crt_left, y0), (crt_right, y0), (crt_right, y1), (crt_left, y1)):
            outline.Append(mm(x), mm(y))
        board.Add(keep)
        print(f"antenna keepout x {crt_left:.1f}..{crt_right:.1f} y {y0:.1f}..{y1:.1f}")

    pad_of = {}
    fp_of_pad = {}
    for ref, fp in footprints.items():
        for pad in fp.Pads():
            if not pad.GetNumber():
                continue
            pad_of[(ref, pad.GetNumber())] = pad
            fp_of_pad[(ref, pad.GetNumber())] = fp
            l, t, r, b = bbox_mm(pad)
            # Block the copper only. Escape stubs carry the track out of the pad.
            grid.mark_rect(0, l, t, r, b)
            if pad.IsOnLayer(pcbnew.B_Cu):
                grid.mark_rect(1, l, t, r, b)

    def in_keepout(x, y):
        return crt_left is not None and crt_left <= x <= crt_right and min(crt_bottom, body_bottom) <= y <= max(crt_bottom, body_bottom)

    def escape_xy(pad, fp):
        px, py = pad_mm(pad)
        nearest = None
        for other in fp.Pads():
            if other is pad or not other.GetNumber():
                continue
            ox, oy = pad_mm(other)
            dist = math.hypot(ox - px, oy - py)
            if nearest is None or dist < nearest[0]:
                nearest = (dist, ox - px, oy - py)
        directions = []
        if nearest and nearest[0] < 4.0:
            sx, sy = nearest[1], nearest[2]
            directions.append((-sy, sx))
            directions.append((sy, -sx))
        center = fp.GetPosition()
        directions.append((px - pcbnew.ToMM(center.x), py - pcbnew.ToMM(center.y)))
        for dx, dy in directions:
            norm = math.hypot(dx, dy) or 1.0
            for dist in (1.6, 2.4, 3.4):
                ex, ey = px + dx / norm * dist, py + dy / norm * dist
                if in_keepout(ex, ey):
                    continue
                if not (1.2 < ex < BOARD_W - 1.2 and 1.2 < ey < BOARD_H - 1.2):
                    continue
                gx, gy = gxy(ex, ey)
                if grid.free(0, gx, gy):
                    return ex, ey
        dx, dy = directions[0]
        norm = math.hypot(dx, dy) or 1.0
        return px + dx / norm * 1.6, py + dy / norm * 1.6

    power = {"+3V3", "VIN_BUCK", "VBAT", "VBUS", "SW"}
    failed = []
    order = sorted(nets, key=lambda n: (n == "GND", len(nets[n]), n))
    for name in order:
        if name == "GND":
            continue
        nodes = []
        seen = set()
        for ref, pin in nets[name]:
            key = (ref, pin)
            if key in pad_of and key not in seen:
                nodes.append(key)
                seen.add(key)
        if len(nodes) < 2:
            continue
        width = PWR_W if name in power else SIG_W
        net = board.FindNet(name)
        remaining = nodes[:]
        while len(remaining) > 1:
            a = remaining.pop(0)
            ax, ay = pad_mm(pad_of[a])
            best = min(remaining, key=lambda n: (pad_mm(pad_of[n])[0] - ax) ** 2 + (pad_mm(pad_of[n])[1] - ay) ** 2)
            remaining.remove(best)
            remaining.insert(0, best)
            pa, pb = pad_of[a], pad_of[best]
            # Stacked pads are already the same copper.
            if math.hypot(pad_mm(pa)[0] - pad_mm(pb)[0], pad_mm(pa)[1] - pad_mm(pb)[1]) < 0.4:
                continue
            ea = escape_xy(pa, fp_of_pad[a])
            eb = escape_xy(pb, fp_of_pad[best])
            def mark_seg(x1, y1, x2, y2):
                inflate = width / 2 + CLEARANCE
                grid.mark_rect(0, min(x1, x2) - inflate, min(y1, y2) - inflate,
                               max(x1, x2) + inflate, max(y1, y2) + inflate)

            add_track(board, net, pcbnew.F_Cu, pad_mm(pa)[0], pad_mm(pa)[1], ea[0], ea[1], width)
            add_track(board, net, pcbnew.F_Cu, pad_mm(pb)[0], pad_mm(pb)[1], eb[0], eb[1], width)
            mark_seg(pad_mm(pa)[0], pad_mm(pa)[1], ea[0], ea[1])
            mark_seg(pad_mm(pb)[0], pad_mm(pb)[1], eb[0], eb[1])
            path = route(grid, ea, eb, allow_bottom=False)
            if path is None:
                path = route(grid, ea, eb, allow_bottom=True)
            if path is None:
                failed.append(f"{name}: {a[0]}.{a[1]} -> {best[0]}.{best[1]}")
                continue
            paint_path(board, grid, net, path, width)

    gnd = board.FindNet("GND")
    for ref, fp in footprints.items():
        for pad in fp.Pads():
            if pad.GetNetname() != "GND" or not pad.GetNumber():
                continue
            x, y = pad_mm(pad)
            ex, ey = escape_xy(pad, fp)
            candidates = [(ex, ey), (x, min(BOARD_H - 2.0, y + 2.2)), (min(BOARD_W - 2.0, x + 2.2), y),
                          (max(2.0, x - 2.2), y), (x, max(32.0, y))]
            placed = False
            for vx, vy in candidates:
                if in_keepout(vx, vy):
                    continue
                if not (1.5 < vx < BOARD_W - 1.5 and 1.5 < vy < BOARD_H - 1.5):
                    continue
                too_close = False
                for other in pad_of.values():
                    if other.GetNetname() == "GND":
                        continue
                    l, t, r, b = bbox_mm(other)
                    if l - 0.45 <= vx <= r + 0.45 and t - 0.45 <= vy <= b + 0.45:
                        too_close = True
                        break
                if too_close:
                    continue
                add_track(board, gnd, pcbnew.F_Cu, x, y, vx, vy, SIG_W)
                add_via(board, gnd, vx, vy)
                grid.mark_disk(0, vx, vy, VIA_D / 2 + CLEARANCE)
                grid.mark_disk(1, vx, vy, VIA_D / 2 + CLEARANCE)
                placed = True
                break
            if not placed:
                failed.append(f"GND via {ref}.{pad.GetNumber()}")

    zone = pcbnew.ZONE(board)
    zone.SetLayer(pcbnew.B_Cu)
    zone.SetNet(gnd)
    zone.SetPadConnection(pcbnew.ZONE_CONNECTION_FULL)
    zone.SetMinThickness(mm(0.2))
    zone.SetLocalClearance(mm(CLEARANCE))
    zone.SetThermalReliefGap(mm(0.3))
    zone.SetThermalReliefSpokeWidth(mm(0.4))
    outline = zone.Outline()
    outline.NewOutline()
    inset = 0.6
    for x, y in ((inset, inset), (BOARD_W - inset, inset), (BOARD_W - inset, BOARD_H - inset), (inset, BOARD_H - inset)):
        outline.Append(mm(x), mm(y))
    board.Add(zone)
    print("zone added")
    if os.environ.get("FC_FILL", "1") == "1":
        board.BuildConnectivity()
        print("connectivity built")
        filler = pcbnew.ZONE_FILLER(board)
        filler.Fill(board.Zones())
        print("zone filled")

    print("saving")
    pcbnew.SaveBoard(str(BOARD_PATH), board)
    print(f"wrote {BOARD_PATH}")
    print(f"unrouted {len(failed)}")
    for item in failed[:40]:
        print(" ", item)


if __name__ == "__main__":
    main()
