"""Rev B frame gate (read-only): python3 mechanical/onshape/check_revb.py from the repo root.

Measures the real Part Studio geometry by FeatureScript evaluation (not the variables that drove it), writes
mechanical/revb-report.json, renders mechanical/frame-revb-iso.png, and exits 1 if any Rev B target fails.
Modifies nothing in Onshape.
"""
import itertools, json, math, os, re, sys

HERE = os.path.dirname(os.path.abspath(__file__))
os.chdir(HERE)  # doc.json and check.render use paths relative to this folder
sys.path.insert(0, HERE)
from build import c, fs_eval, unwrap, feature_errors  # noqa: E402
from check import render  # noqa: E402
from frame import PARTS  # noqa: E402

st = json.load(open("doc.json"))
did, wid, ps, F = st["did"], st["wid"], st["ps"], st["F"]

# Same densities as check.py (g/cm^3). shortcut: printed parts at 100 % infill (upper bound).
RHO = {"Bottom plate": 1.55, "Top plate": 1.55, "Arm": 1.55, "Motor mount": 1.21,
       "Stack column M3x25": 2.70, "Battery tray": 1.27, "GPS mast": 1.27}
THRUST_GF = 245.0  # EMAX ECO Micro 1404 6000KV, Gemfan 3028, 8 V, 100 % throttle, static bench (sizing-study.md)
BOUGHT = [  # item, mass g, basis, source/assumption
    ("Motors 4x EMAX ECO Micro 1404 6000KV", 4 * 8.6, "catalogue", "EMAX product page, 8.6 g without leads"),
    ("Motor leads 4x 100 mm 28 AWG", 4 * 0.5, "estimate", "copper + insulation, not on the EMAX sheet"),
    ("Flight controller Rev B (36x36 board, ESP32-S3 module, populated)", 10.0, "estimate", "not built or weighed"),
    ("GPS mast module (NEO-M8N + 25 mm patch)", 12.0, "estimate", "typical M8N mast module, no part chosen"),
    ("Props 4x Gemfan WinDancer 3028 3-blade", 4 * 1.49, "catalogue", "retailer listings, 1.49 g each"),
    ("4-in-1 ESC, 30.5 mm, >= 15 A per channel", 8.0, "estimate", "no part chosen"),
    ("LiPo 2S 1000 mAh, >= 45C", 60.0, "estimate", "listed 2S 1000 mAh packs span 44-66 g; upper-middle value"),
    ("Hardware: M3/M2 screws, nuts, spacers, grommets, strap, XT30, wiring", 25.0, "estimate", "not counted"),
]

groups = ", ".join(f'"{k}": "{F[k]}"' for k in PARTS)
GEO = '''function(context is Context, queries is map) {
  var groups = {GROUPS};
  var props = evaluateQuery(context, qSketchRegion(makeId("PROPS")));
  var out = {"parts": [], "props": [], "pp": []};
  for (var g in groups) {
    for (var b in evaluateQuery(context, qCreatedBy(makeId(g.value), EntityType.BODY))) {
      var bb = evBox3d(context, {"topology": b, "tight": true});
      var zt = bb.maxCorner[2];
      var cyl = [];
      for (var f in evaluateQuery(context, qGeometry(qOwnedByBody(b, EntityType.FACE), GeometryType.CYLINDER))) {
        var s = evSurfaceDefinition(context, {"face": f});
        cyl = append(cyl, [s.radius / millimeter, s.coordSystem.origin[0] / millimeter, s.coordSystem.origin[1] / millimeter, s.coordSystem.zAxis[2]]);
      }
      var lines = [];
      for (var e in evaluateQuery(context, qGeometry(qOwnedByBody(b, EntityType.EDGE), GeometryType.LINE))) {
        var eb = evBox3d(context, {"topology": e, "tight": true});
        if (abs(eb.minCorner[2] - zt) < 1e-7 * meter && abs(eb.maxCorner[2] - zt) < 1e-7 * meter) {
          var t = evEdgeTangentLines(context, {"edge": e, "parameters": [0, 1]});
          lines = append(lines, [t[0].origin[0] / millimeter, t[0].origin[1] / millimeter, t[1].origin[0] / millimeter, t[1].origin[1] / millimeter]);
        }
      }
      var top = [];
      for (var f in evaluateQuery(context, qGeometry(qOwnedByBody(b, EntityType.FACE), GeometryType.PLANE))) {
        var fb = evBox3d(context, {"topology": f, "tight": true});
        if (abs(fb.minCorner[2] - zt) < 1e-7 * meter && abs(fb.maxCorner[2] - zt) < 1e-7 * meter)
          top = append(top, [(fb.maxCorner[0] - fb.minCorner[0]) / millimeter, (fb.maxCorner[1] - fb.minCorner[1]) / millimeter, evArea(context, {"entities": f}) / millimeter^2]);
      }
      var d = [];
      for (var r in props)
        d = append(d, evDistance(context, {"side0": r, "side1": b}).distance / millimeter);
      out.parts = append(out.parts, {"key": g.key, "vol": evVolume(context, {"entities": b}) / meter^3 * 1e9,
        "min": [bb.minCorner[0] / millimeter, bb.minCorner[1] / millimeter, bb.minCorner[2] / millimeter],
        "max": [bb.maxCorner[0] / millimeter, bb.maxCorner[1] / millimeter, zt / millimeter],
        "cyl": cyl, "lines": lines, "top": top, "d": d});
    }
  }
  for (var r in props) {
    var p = evApproximateCentroid(context, {"entities": r});
    out.props = append(out.props, [p[0] / millimeter, p[1] / millimeter, p[2] / millimeter, evArea(context, {"entities": r}) / millimeter^2]);
  }
  for (var i = 0; i < size(props); i += 1)
    for (var j = i + 1; j < size(props); j += 1)
      out.pp = append(out.pp, evDistance(context, {"side0": props[i], "side1": props[j]}).distance / millimeter);
  return out;
}'''.replace("GROUPS", groups).replace("PROPS", F["props"])


def holes(p):
    """Unique vertical cylinders -> sorted [(d, x, y)]; a full cylinder can come back as two faces."""
    u = {(round(2 * r, 3), round(x, 3), round(y, 3)) for r, x, y, az in p["cyl"] if abs(abs(az) - 1) < 1e-9}
    return sorted(u)


def is_square(pts, side, tol):
    """4 points on a square of the given side: 4 equal sides and 2 diagonals of side*sqrt(2)."""
    ds = sorted(math.dist(a, b) for a, b in itertools.combinations(pts, 2))
    return len(pts) == 4 and all(abs(x - side) <= tol for x in ds[:4]) and all(abs(x - side * math.sqrt(2)) <= tol * 1.5 for x in ds[4:])


def outline(p):
    pts = {(round(x, 2), round(y, 2)) for l in p["lines"] for x, y in (l[:2], l[2:])}
    return sorted(pts, key=lambda q: math.atan2(q[1], q[0]))


def main():
    fails = []
    errs, nfeat = feature_errors(did, wid, ps)
    if errs:
        fails.append(f"feature errors: {errs}")
    g = unwrap(fs_eval(did, wid, ps, GEO)[0])
    parts = g["parts"]
    for p in parts:
        p["name"] = PARTS[p["key"]][0]
    by = lambda n: [p for p in parts if p["name"] == n]

    # variables, as text from the variable table
    vs = {v["name"]: v["expression"] for v in c.get(f"/variables/d/{did}/w/{wid}/e/{ps}/variables")[0]["variables"]}
    arm_var = float(re.match(r"([\d.]+) mm", vs["arm_length"]).group(1))
    if abs(arm_var - 75) > 0.01:
        fails.append(f"arm_length variable {arm_var} != 75 mm")

    # motor mounts and arms: four smallest holes = motor bolt square; its centre = motor axis = shaft hole centre
    mounts = []
    for p in by("Motor mount") + by("Arm"):
        h = holes(p)
        bolts = h[:4]
        cx, cy = sum(b[1] for b in bolts) / 4, sum(b[2] for b in bolts) / 4
        shaft = min(h[4:], key=lambda q: math.hypot(q[1] - cx, q[2] - cy))
        if math.hypot(shaft[1] - cx, shaft[2] - cy) > 0.01:
            fails.append(f"{p['name']}: no shaft hole on the motor axis ({cx:.2f}, {cy:.2f})")
        side = sorted(math.dist(a[1:], b[1:]) for a, b in itertools.combinations(bolts, 2))[0]
        ok = all(2.0 <= d <= 2.4 for d, _, _ in bolts) and is_square([b[1:] for b in bolts], 9.0, 0.05)
        mounts.append({"part": p["name"], "axis_xy": [shaft[1], shaft[2]], "axis_radius": math.hypot(shaft[1], shaft[2]),
                       "shaft_d": shaft[0], "holes": [{"d": d, "x": x, "y": y} for d, x, y in bolts],
                       "square_side": side, "ok": ok})
        if not ok:
            fails.append(f"{p['name']} at {shaft[1:]}: motor holes {bolts} not 4x 2.0-2.4 on a 9.0 +/-0.05 square")
    if len([m for m in mounts if m["part"] == "Motor mount"]) != 4:
        fails.append("expected 4 motor mounts")
    radii = [m["axis_radius"] for m in mounts]

    # plates: holes, stack holes, outline
    plates = {}
    for n in ("Bottom plate", "Top plate"):
        (p,) = by(n)
        h = holes(p)
        stack = [x for x in h if 3.0 <= x[0] <= 3.4 and abs(abs(x[1]) - 15.25) <= 0.05 and abs(abs(x[2]) - 15.25) <= 0.05]
        ok = len(stack) == 4 and len({(x[1] > 0, x[2] > 0) for x in stack}) == 4
        plates[n] = {"size_xy": [p["max"][0] - p["min"][0], p["max"][1] - p["min"][1]], "z": [p["min"][2], p["max"][2]],
                     "plan_area_mm2": max(t[2] for t in p["top"]), "outline_xy": outline(p),
                     "holes": [{"d": d, "x": x, "y": y} for d, x, y in h], "stack_holes": [{"d": d, "x": x, "y": y} for d, x, y in stack],
                     "ok": ok}
        if not ok:
            fails.append(f"{n}: stack holes {stack}, need four 3.0-3.4 mm at (+/-15.25, +/-15.25) +/-0.05")

    # props: disc size, prop-to-prop, prop-to-frame excluding each prop's own mount and arm
    dprop = [2 * math.sqrt(a / math.pi) for *_, a in g["props"]]
    pp_gap = min(g["pp"])
    clear, worst = [], (1e9, None)
    for k, (x, y, z, _) in enumerate(g["props"]):
        best = {}
        for p in parts:
            own = p["name"] in ("Motor mount", "Arm") and p["min"][0] <= x <= p["max"][0] and p["min"][1] <= y <= p["max"][1]
            if not own:
                best[p["name"]] = min(p["d"][k], best.get(p["name"], 1e9))
        n = min(best, key=best.get)
        clear.append({"prop_xy": [x, y], "hub_z": z, "nearest_part": n, "distance": best[n], "by_part": best})
        worst = min(worst, (best[n], n))
    if pp_gap < 20:
        fails.append(f"prop-to-prop gap {pp_gap:.2f} < 20 mm")
    if worst[0] < 5:
        fails.append(f"prop-to-frame {worst[0]:.2f} mm to {worst[1]} < 5 mm")

    # GPS pad: top planar face of the mast
    (mast,) = by("GPS mast")
    pad = max(mast["top"], key=lambda t: t[2])
    others_top = max(p["max"][2] for p in parts if p is not mast)
    gps = {"size_xy": pad[:2], "area_mm2": pad[2], "top_z": mast["max"][2], "highest_other_part_z": others_top,
           "above_top_plate_mm": mast["max"][2] - plates["Top plate"]["z"][1],
           "mast_xy": [(mast["min"][0] + mast["max"][0]) / 2, (mast["min"][1] + mast["max"][1]) / 2]}
    if not (min(pad[:2]) >= 25 and mast["max"][2] > others_top):
        fails.append(f"GPS pad {pad[:2]} at Z {mast['max'][2]:.2f}; need >= 25 x 25 above every part (highest other {others_top:.2f})")

    # mass and T/W
    frame = {}
    for p in parts:
        q, v = frame.get(p["name"], (0, 0.0))
        frame[p["name"]] = (q + 1, v + p["vol"])
    frame_rows = [{"item": n, "qty": q, "volume_cm3": v / 1000, "density_g_cm3": RHO[n], "mass_g": v / 1000 * RHO[n],
                   "basis": "measured (Onshape volume x density)"} for n, (q, v) in frame.items()]
    frame_g = sum(r["mass_g"] for r in frame_rows)
    bought = [{"item": i, "mass_g": m, "basis": b, "source": s} for i, m, b, s in BOUGHT]
    auw = frame_g + sum(b["mass_g"] for b in bought)
    thrust = 4 * THRUST_GF
    tw = thrust / auw
    est = sum(b["mass_g"] for b in bought if b["basis"] == "estimate")
    if tw < 2.0:
        fails.append(f"T/W {tw:.2f} < 2.0")

    rep = {
        "document": {"did": did, "wid": wid, "ps": ps, "rev_a_version": st.get("versions", {}).get("Rev A")},
        "feature_count": nfeat, "feature_errors": errs,
        "variables": vs, "arm_length_mm": arm_var,
        "motor_axis_radius_mm": {"min": min(radii), "max": max(radii)}, "wheelbase_mm": 2 * sum(radii) / len(radii),
        "motor_mounts": mounts, "plates": plates,
        "props": {"diameter_mm": dprop, "min_prop_to_prop_gap_mm": pp_gap, "clearances": clear,
                  "min_prop_to_frame_mm": worst[0], "min_prop_to_frame_part": worst[1]},
        "gps_pad": gps,
        "mass": {"frame": frame_rows, "frame_g": frame_g, "bought": bought, "auw_g": auw, "estimated_g": est},
        "thrust": {"per_motor_gf": THRUST_GF, "total_gf": thrust,
                   "source": "EMAX ECO Micro 1404 6000KV, Gemfan 3028 3-blade, 8 V, 100 % throttle, static bench"},
        "tw": tw, "tw_if_15g_heavier": thrust / (auw + 15),
        "fails": fails, "pass": not fails,
    }
    size, frac, std = render("../frame-revb-iso.png")
    rep["render"] = {"file": "mechanical/frame-revb-iso.png", "size": list(size), "geometry_fraction": frac}
    rep = json.loads(json.dumps(rep), parse_float=lambda x: round(float(x), 6))  # stable across runs (last-bit FP noise)
    json.dump(rep, open("../revb-report.json", "w"), indent=1)

    print(f"features {nfeat}, errors {errs or 0}; arm_length {arm_var} mm; motor axis r {min(radii):.3f}-{max(radii):.3f} mm")
    print(f"motor squares {sorted({round(m['square_side'], 3) for m in mounts})} mm; holes {sorted({h['d'] for m in mounts for h in m['holes']})} mm")
    for n, p in plates.items():
        print(f"{n}: {p['size_xy'][0]:.1f} x {p['size_xy'][1]:.1f} mm, stack holes {[(h['d'], h['x'], h['y']) for h in p['stack_holes']]}")
    print(f"prop-to-prop {pp_gap:.2f} mm; prop-to-frame {worst[0]:.2f} mm ({worst[1]})")
    print(f"GPS pad {pad[0]:.1f} x {pad[1]:.1f} mm at Z {gps['top_z']:.2f} (next highest part {others_top:.2f})")
    print(f"frame {frame_g:.1f} g, AUW {auw:.1f} g, thrust {thrust:.0f} gf, T/W {tw:.2f} (+15 g: {rep['tw_if_15g_heavier']:.2f})")
    print("PASS" if not fails else "FAIL:\n  " + "\n  ".join(fails))
    sys.exit(1 if fails else 0)


if __name__ == "__main__":
    main()
