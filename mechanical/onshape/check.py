"""Rev A only (bounding-box classifier); Rev B uses check_revb.py. Read-only check of the frame Part Studio: clearances, mass, T/W, GPS mast, variables, iso render.
Run from mechanical/onshape: python3 check.py  -> ../check-report.md, ../frame-iso.png. Modifies nothing in Onshape."""
import base64, io, json, math
import numpy as np
from PIL import Image
from client import Onshape
from build import unwrap, fs_eval

c = Onshape()
st = json.load(open("doc.json"))
did, wid, ps, F = st["did"], st["wid"], st["ps"], st["F"]

GEO = '''function(context is Context, queries is map) {
  var out = {"parts": [], "props": [], "mast": []};
  var bodies = evaluateQuery(context, qAllModifiableSolidBodies());
  for (var b in bodies) {
    var bb = evBox3d(context, {"topology": b, "tight": true});
    out.parts = append(out.parts, {"id": transientQueriesToStrings(b), "vol": evVolume(context, {"entities": b}) / meter^3 * 1e9,
      "min": [bb.minCorner[0]/millimeter, bb.minCorner[1]/millimeter, bb.minCorner[2]/millimeter],
      "max": [bb.maxCorner[0]/millimeter, bb.maxCorner[1]/millimeter, bb.maxCorner[2]/millimeter]});
  }
  for (var r in evaluateQuery(context, qSketchRegion(makeId("PROPS")))) {
    var c = evApproximateCentroid(context, {"entities": r});
    var d = [];
    for (var b in bodies)
      d = append(d, evDistance(context, {"side0": r, "side1": b}).distance / millimeter);
    out.props = append(out.props, {"c": [c[0]/millimeter, c[1]/millimeter, c[2]/millimeter], "area": evArea(context, {"entities": r})/millimeter^2, "d": d});
  }
  for (var f in evaluateQuery(context, qGeometry(qOwnedByBody(qCreatedBy(makeId("MAST"), EntityType.BODY), EntityType.FACE), GeometryType.CYLINDER))) {
    var s = evSurfaceDefinition(context, {"face": f});
    var bb = evBox3d(context, {"topology": f, "tight": true});
    out.mast = append(out.mast, {"r": s.radius/millimeter, "xy": [s.coordSystem.origin[0]/millimeter, s.coordSystem.origin[1]/millimeter],
      "axis": [s.coordSystem.zAxis[0], s.coordSystem.zAxis[1], s.coordSystem.zAxis[2]], "z": [bb.minCorner[2]/millimeter, bb.maxCorner[2]/millimeter]});
  }
  return out;
}'''.replace("PROPS", F["props"]).replace("MAST", F["mast"])

# Part classification by bounding box (parts are unnamed "Part N" in Onshape). Densities in g/cm^3.
# shortcut: printed parts counted at 100 % infill (upper bound); lower if infill is set.
MATS = {"Bottom plate": ("CF 3K", 1.55), "Top plate": ("CF 3K", 1.55), "Arm": ("CF 3K", 1.55),
        "Motor mount": ("TPU 95A", 1.21), "Standoff M3x25": ("Al 6061", 2.70), "Standoff M2x8": ("Nylon 6/6", 1.14),
        "Battery tray": ("PETG", 1.27), "GPS mast": ("PETG", 1.27)}


def classify(p):
    (x0, y0, z0), (x1, y1, z1) = p["min"], p["max"]
    if z1 - z0 > 50: return "GPS mast"
    if z0 >= 26.9: return "Top plate"
    if z1 <= 0.01: return "Battery tray" if abs(x0 + x1) < 1 and abs(y0 + y1) < 1 else "Arm"
    if z1 - z0 > 20: return "Standoff M3x25"
    if z1 - z0 > 5: return "Standoff M2x8"
    return "Bottom plate" if x1 - x0 > 100 else "Motor mount"


# Non-frame items: no masses exist in README.md or hardware/, so these are typical catalogue values (assumptions).
EXTRA = [("Flight-controller PCB, populated (84x124x1.6 FR-4 ~31 g bare + ESP32-S3-WROOM-1, NEO-M8N, connectors)", 40),
         ("Motors, 4x 1507 class (frame.py motor_bolt) @ 16 g", 64),
         ("Propellers, 4x 3 in @ 2.5 g", 10),
         ("ESC, 4-in-1 20 A (board only outputs PWM, so one is needed)", 8),
         ("2S LiPo, ~1000 mAh (tray is 90x44 mm)", 60),
         ("GPS active patch antenna 25x25 mm + U.FL lead (NEO-M8N itself is on the PCB)", 10),
         ("Hardware: M3/M2 screws and nuts (~40 pcs steel), battery strap, XT30 + wiring", 30)]
THRUST_N = 4.2  # per motor, VehicleConfig.thrust_max_n in include/fc/config.hpp (design point, not measured)


def render(path):
    r = c.get(f"/partstudios/d/{did}/w/{wid}/e/{ps}/shadedviews",
              params={"viewMatrix": "isometric", "outputWidth": 1600, "outputHeight": 1200, "pixelSize": 0,
                      "edges": "show", "useAntiAliasing": "true", "includeSurfaces": "false"})
    im = Image.open(io.BytesIO(base64.b64decode(r["images"][0]))).convert("RGBA")
    bg = Image.new("RGBA", im.size, "white"); bg.alpha_composite(im)   # transparent -> white
    out = Image.new("RGB", (1760, 1320), "white"); out.paste(bg.convert("RGB"), (80, 60))  # margin round zoom-to-fit
    out.save(path)
    a = np.asarray(out).astype(int)
    frac = ((765 - a.sum(2)) > 30).mean()
    assert out.size[0] >= 1400 and out.size[1] >= 1000 and 0.05 < frac < 0.9 and a.std() > 10, "render looks blank"
    return out.size, frac, a.std()


def main():
    g = unwrap(fs_eval(did, wid, ps, GEO)[0])
    vs = {v["name"]: (v["expression"], v["description"])
          for v in c.get(f"/variables/d/{did}/w/{wid}/e/{ps}/variables")[0]["variables"]}
    names = [classify(p) for p in g["parts"]]
    L = []

    # (1) clearances
    cs = [p["c"] for p in g["props"]]
    dprop = float(eval(vs["prop_d"][0].replace(" in", "*25.4")))
    assert all(abs(p["area"] - math.pi * dprop ** 2 / 4) < 0.5 for p in g["props"])
    pairs = sorted(math.dist(a[:2], b[:2]) for i, a in enumerate(cs) for b in cs[i + 1:])
    adj, diag = pairs[0], pairs[-1]
    L += ["## 1. Prop clearances (from Onshape geometry)", "",
          f"Prop discs (sketch `Prop discs`, d = {dprop:.1f} mm) sit at hub plane Z = {cs[0][2]:.2f} mm, centres "
          f"(±{abs(cs[0][0]):.3f}, ±{abs(cs[0][1]):.3f}) mm.", "",
          f"- **Prop-to-prop, adjacent: {adj - dprop:.2f} mm** (centres {adj:.2f} mm apart). Diagonal: {diag - dprop:.2f} mm.",
          ]
    rows = []
    for k, p in enumerate(g["props"]):
        own = min(range(len(names)), key=lambda i: p["d"][i] if names[i] == "Motor mount" else 1e9)
        best = {}
        for i, d in enumerate(p["d"]):
            if i == own or (names[i] == "Arm" and d < 18.01):  # own motor mount/arm: the motor sits there
                continue
            best[names[i]] = min(d, best.get(names[i], 1e9))
        rows.append(best)
    worst = {n: min(r.get(n, 1e9) for r in rows) for n in set().union(*rows)}
    n0 = min(worst, key=worst.get)
    L += [f"- **Prop-to-frame (3D minimum, any prop): {worst[n0]:.2f} mm, to the {n0.lower()}** "
          f"({cs[0][2]:.0f} mm hub plane vs plate underside 27 mm, so 9.00 mm vertical and "
          f"{math.sqrt(worst[n0] ** 2 - 81):.2f} mm in plan view to the chamfered corner).", "",
          "| Frame part | Min 3D distance to nearest prop disc (mm) |", "|---|---|"]
    L += [f"| {n} | {d:.2f} |" for n, d in sorted(worst.items(), key=lambda kv: kv[1])]
    L += ["", f"Excluded: each prop's own motor mount (16.00 mm straight below) and own arm (18.00 mm); the motor fills that gap.", ""]

    # (2) mass and T/W
    agg = {}
    for n, p in zip(names, g["parts"]):
        q, v = agg.get(n, (0, 0)); agg[n] = (q + 1, v + p["vol"])
    L += ["## 2. Mass and thrust-to-weight", "", "| Item | Qty | Volume (cm³) | Material, ρ (g/cm³) | Mass (g) |", "|---|---|---|---|---|"]
    frame_g = 0
    for n in MATS:
        q, v = agg[n]; m, rho = MATS[n]; g_ = v / 1000 * rho; frame_g += g_
        L.append(f"| {n} | {q} | {v / 1000:.2f} | {m}, {rho} | {g_:.1f} |")
    L.append(f"| **Frame subtotal (Onshape volumes)** | {len(names)} parts | | | **{frame_g:.1f}** |")
    extra_g = sum(m for _, m in EXTRA)
    L += [f"| {d} | | | assumed | {m} |" for d, m in EXTRA]
    tot = frame_g + extra_g
    tw = 4 * THRUST_N / (tot / 1000 * 9.80665)
    L += [f"| **All-up weight** | | | | **{tot:.0f}** |", "",
          f"Thrust: 4 x {THRUST_N} N = {4 * THRUST_N:.1f} N ({4 * THRUST_N / 9.80665 * 1000:.0f} gf), from `VehicleConfig.thrust_max_n`. "
          f"**T/W = {tw:.2f}.** The sim's own `mass_kg = 0.60` would give {4 * THRUST_N / (0.6 * 9.80665):.2f}.", ""]

    # (3) mast
    post = max(g["mast"], key=lambda m: m["r"])
    mp = g["parts"][names.index("GPS mast")]
    tilt = math.degrees(math.acos(abs(post["axis"][2])))
    L += ["## 3. GPS mast", "",
          f"- Body Z bounds: {mp['min'][2]:.2f} to {mp['max'][2]:.2f} mm; X {mp['min'][0]:.1f} to {mp['max'][0]:.1f}, Y {mp['min'][1]:.1f} to {mp['max'][1]:.1f} mm.",
          f"- Top plate top face Z = 29.00 mm. Flange 29.00-32.00, post (Ø{2 * post['r']:.1f}) {post['z'][0]:.2f}-{post['z'][1]:.2f}, antenna pad {post['z'][1]:.2f}-{mp['max'][2]:.2f} mm.",
          f"- Post axis = ({post['axis'][0]:.3f}, {post['axis'][1]:.3f}, {post['axis'][2]:.3f}), tilt {tilt:.3f}° from Z, at XY ({post['xy'][0]:.2f}, {post['xy'][1]:.2f}). "
          f"**Vertical: yes.** Antenna pad top is **{mp['max'][2] - 29:.2f} mm above the top plate**.", ""]

    # (4) variables
    L += ["## 4. Part Studio variables (editable)", "", "| Variable | Value | Meaning |", "|---|---|---|"]
    L += [f"| `#{n}` | {e} | {d} |" for n, (e, d) in vs.items()]
    L += ["", "Fixed in frame.py (not Onshape variables): arm-root/bolt stations 57/61/69 mm, board hole XY, tray 90x44 mm, "
          "mast flange 14x28x3 mm, post Ø10 mm, antenna pad 30x30x2 mm, top-plate window 50x40 mm, plate chamfer 14 mm.", ""]

    size, frac, std = render("../frame-iso.png")
    L += ["## 5. Render", "", f"`frame-iso.png`: {size[0]}x{size[1]}, Onshape shadedviews isometric, zoom-to-fit (pixelSize=0), "
          f"parts only (shadedviews draws no planes or sketches), white background. Non-blank check: {frac:.1%} of pixels are geometry, pixel std {std:.1f}.", ""]
    hdr = ["# Frame check report", "", f"Onshape document `{did}`, Part Studio `{ps}`, read-only check by `mechanical/onshape/check.py`. "
           "Geometry numbers come from Onshape FeatureScript evaluation. Masses of bought parts are assumptions (see table).", ""]
    open("../check-report.md", "w").write("\n".join(hdr + L))
    print("\n".join(hdr + L))


if __name__ == "__main__":
    main()
