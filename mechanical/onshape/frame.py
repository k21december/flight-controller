"""Frame Part Studio: variables, named sketches and features, built through the Onshape REST API.

Axes: X forward, Y left, Z up. Z = 0 is the underside of the bottom plate (= top face of the arms).
Every number here is sized in mechanical/README.md.
"""
import math
from features import (Sketch, variable, offset_plane, extrude, rotate, circular_pattern, FRONT, TOP)

R2 = math.sqrt(2)

VARS = [  # name, expression, kind, description
    ("arm_length", "75 mm", "LENGTH", "Frame centre to motor axis, along the arm (150 mm wheelbase, Rev B)"),
    ("prop_d", "3 in", "LENGTH", "Propeller diameter (3-inch class)"),
    ("plate_t", "2 mm", "LENGTH", "Top and bottom plate thickness (carbon)"),
    ("standoff_h", "25 mm", "LENGTH", "Frame standoff height between plates"),
    ("arm_t", "4 mm", "LENGTH", "Arm thickness (carbon)"),
    ("arm_w", "12 mm", "LENGTH", "Arm width"),
    ("mount_d", "22 mm", "LENGTH", "Motor mount pad diameter"),
    ("mount_t", "2 mm", "LENGTH", "Motor mount pad thickness"),
    ("motor_bolt", "9 mm", "LENGTH", "Motor bolt square, M2 (EMAX ECO Micro 1404)"),
    ("motor_h", "16 mm", "LENGTH", "Motor base to prop hub plane"),
    ("plate_l", "56 mm", "LENGTH", "Top plate length along X (30.5 stack, 36 mm board)"),
    ("plate_w", "56 mm", "LENGTH", "Top plate width along Y"),
    ("bot_l", "90 mm", "LENGTH", "Bottom plate length along X (carries the 90 mm tray)"),
    ("bot_w", "64 mm", "LENGTH", "Bottom plate width along Y (room for the outer arm bolts)"),
    ("stack_pitch", "30.5 mm", "LENGTH", "M3 stack hole square (FC and 4-in-1 ESC)"),
    ("mast_h", "60 mm", "LENGTH", "GPS mast post height above its flange"),
    ("gps_pad", "30 mm", "LENGTH", "GPS pad side (NEO-M8N mast module is about 25 x 25 mm)"),
]

ARM_LEN = 75.0                                             # nominal sketch positions; #arm_length drives them
STACK = 30.5 / 2                                           # stack holes at (+/-15.25, +/-15.25)
# Radial stations along each arm. Root 26 clears the M3 stack bolt head (21.57 + 2.75 = 24.3 mm radius).
ARM_ROOT, ARM_BOLT_IN, ARM_BOLT_OUT = 26.0, 30.0, 38.0
TRAY_HOLES = [(40, 18), (40, -18), (-40, 18), (-40, -18)]  # 15.6 mm off the arm axes, so the bosses miss the arms
MAST_X, MAST_HOLES = -15.0, [(-15.0, 6.0), (-15.0, -6.0)]  # inboard, between the rear stack bolts
DIAG = [(1, 1), (1, -1), (-1, 1), (-1, -1)]


def plane_q(fid):
    return f'qCreatedBy(makeId("{fid}"), EntityType.FACE)'


def plate_outline(sk, L, W, ch, lvar="plate_l", wvar="plate_w"):
    a, b = L / 2, W / 2
    pts = [(a, -b + ch), (a, b - ch), (a - ch, b), (-a + ch, b), (-a, b - ch), (-a, -b + ch), (-a + ch, -b), (a - ch, -b)]
    ids = sk.polyline(pts)
    for k in (0, 4):
        sk.con("VERTICAL", ids[k])
    for k in (2, 6):
        sk.con("HORIZONTAL", ids[k])
    sk.dim(ids[0], None, f"#{lvar} / 2", "HORIZONTAL", origin_second=True)
    sk.dim(ids[4], None, f"#{lvar} / 2", "HORIZONTAL", origin_second=True)
    sk.dim(ids[2], None, f"#{wvar} / 2", "VERTICAL", origin_second=True)
    sk.dim(ids[6], None, f"#{wvar} / 2", "VERTICAL", origin_second=True)
    for k in (2, 4, 6):  # equal chamfers keep the outline symmetric when L or W change
        sk.con("EQUAL", ids[k + 1], ids[1])


def hole(sk, x, y, d, dims=False, expr=None):
    c = sk.circle(x, y, d)
    sk.diameter(c, f"{d} mm")
    if dims:
        sk.dim(f"{c}.center", None, expr or f"{abs(x)} mm", "HORIZONTAL", origin_second=True)
        if y:
            sk.dim(f"{c}.center", None, expr or f"{abs(y)} mm", "VERTICAL", origin_second=True)
        else:
            sk.con_origin("HORIZONTAL", f"{c}.center")
    return c


def tip_point(sk):
    """Construction point at the motor axis on +X, driven by #arm_length."""
    p = sk.point(ARM_LEN, 0)
    sk.con_origin("HORIZONTAL", p)
    sk.dim(p, None, "#arm_length", "HORIZONTAL", origin_second=True)
    return p


def motor_holes(sk, p, x0):
    """M2 motor bolt square plus a 5 mm shaft/circlip relief, all located from the tip point."""
    for sx, sy in [(1, 1), (1, -1), (-1, 1), (-1, -1)]:
        c = sk.circle(x0 + 4.5 * sx, 4.5 * sy, 2.2)
        sk.diameter(c, "2.2 mm")
        sk.dim(f"{c}.center", p, "#motor_bolt / 2", "HORIZONTAL")
        sk.dim(f"{c}.center", p, "#motor_bolt / 2", "VERTICAL")
    c = sk.circle(x0, 0, 5)
    sk.diameter(c, "5 mm")
    sk.con("COINCIDENT", f"{c}.center", p)


def build(add):
    """add(feature_json) -> featureId. Returns a dict of feature ids by key."""
    F = {}
    for n, e, k, d in VARS:
        add(variable(n, e, k, d))

    sk = Sketch("Z axis", FRONT)
    l = sk.line(0, 0, 0, 50, construction=False)
    sk.con_origin("COINCIDENT", f"{l}.start")
    sk.con("VERTICAL", l)
    F["zaxis"] = add(sk.json())
    zq = f'qCreatedBy(makeId("{F["zaxis"]}"), EntityType.EDGE)'

    F["pl_bot_top"] = add(offset_plane("Plane bottom plate top", "#plate_t"))
    F["pl_top"] = add(offset_plane("Plane top plate underside", "#plate_t + #standoff_h"))
    F["pl_top_top"] = add(offset_plane("Plane top plate top", "2 * #plate_t + #standoff_h"))
    F["pl_mast"] = add(offset_plane("Plane mast flange top", "2 * #plate_t + #standoff_h + 3 mm"))
    F["pl_mast_top"] = add(offset_plane("Plane mast top", "2 * #plate_t + #standoff_h + 3 mm + #mast_h"))
    F["pl_prop"] = add(offset_plane("Plane prop hub", "#mount_t + #motor_h"))
    F["pl_arm_bot"] = add(offset_plane("Plane arm underside", "#arm_t", below=True))

    # Bottom plate
    sk = Sketch("Bottom plate sketch")
    plate_outline(sk, 90, 64, 12, "bot_l", "bot_w")
    for sx, sy in DIAG:
        for r in (ARM_BOLT_IN, ARM_BOLT_OUT):
            hole(sk, sx * r / R2, sy * r / R2, 3.2)
    for x, y in TRAY_HOLES:
        hole(sk, x, y, 3.2)
    for sx, sy in DIAG:
        hole(sk, sx * STACK, sy * STACK, 3.2, dims=True, expr="#stack_pitch / 2")
    F["sk_bot"] = add(sk.json())
    F["bot"] = add(extrude("Bottom plate", F["sk_bot"], "#plate_t"))

    # Arms: one along +X, rotated 45 deg, patterned x4
    sk = Sketch("Arm sketch")
    p = tip_point(sk)
    ids = sk.rect((ARM_ROOT + ARM_LEN) / 2, 0, ARM_LEN - ARM_ROOT, 12, h_expr="#arm_w")
    sk.con("COINCIDENT", p, ids[1])                      # rectangle ends at the motor axis
    sk.dim(ids[3], None, f"{ARM_ROOT} mm", "HORIZONTAL", origin_second=True)
    sk.dim(ids[2], None, "#arm_w / 2", "VERTICAL", origin_second=True)  # keeps the arm centred on its axis
    pad = sk.circle(ARM_LEN, 0, 22)
    sk.diameter(pad, "#mount_d")
    sk.con("COINCIDENT", f"{pad}.center", p)
    for r in (ARM_BOLT_IN, ARM_BOLT_OUT):
        hole(sk, r, 0, 3.2, dims=True)
    motor_holes(sk, p, ARM_LEN)
    F["sk_arm"] = add(sk.json())
    F["arm"] = add(extrude("Arm", F["sk_arm"], "#arm_t", down=True))
    armq = f'qCreatedBy(makeId("{F["arm"]}"), EntityType.BODY)'
    F["arm_rot"] = add(rotate("Arm to X layout", armq, zq, "45 deg"))
    F["arm_pat"] = add(circular_pattern("Arm pattern", armq, zq, 4))

    # Motor mounts
    sk = Sketch("Motor mount sketch")
    p = tip_point(sk)
    pad = sk.circle(ARM_LEN, 0, 22)
    sk.diameter(pad, "#mount_d")
    sk.con("COINCIDENT", f"{pad}.center", p)
    motor_holes(sk, p, ARM_LEN)
    F["sk_mm"] = add(sk.json())
    F["mm"] = add(extrude("Motor mount", F["sk_mm"], "#mount_t"))
    mmq = f'qCreatedBy(makeId("{F["mm"]}"), EntityType.BODY)'
    F["mm_rot"] = add(rotate("Motor mount to X layout", mmq, zq, "45 deg"))
    F["mm_pat"] = add(circular_pattern("Motor mount pattern", mmq, zq, 4))

    # Stack columns on the 30.5 pattern: they are the frame standoffs too. Modelled as one 5 mm aluminium
    # cylinder each; the real column is an M3 through-bolt with spacers, the ESC and FC on grommets between them.
    sk = Sketch("Frame standoff sketch", plane_q(F["pl_bot_top"]))
    for sx, sy in DIAG:
        o = hole(sk, sx * STACK, sy * STACK, 5, dims=True, expr="#stack_pitch / 2")
        i = sk.circle(sx * STACK, sy * STACK, 2.5)
        sk.diameter(i, "2.5 mm")
        sk.con("CONCENTRIC", o, i)
    F["sk_so"] = add(sk.json())
    F["so"] = add(extrude("Frame standoffs", F["sk_so"], "#standoff_h"))

    # Top plate
    sk = Sketch("Top plate sketch", plane_q(F["pl_top"]))
    plate_outline(sk, 56, 56, 14)
    for sx, sy in DIAG:
        hole(sk, sx * STACK, sy * STACK, 3.2, dims=True, expr="#stack_pitch / 2")
    for x, y in MAST_HOLES:
        hole(sk, x, y, 3.2)
    F["sk_top"] = add(sk.json())
    F["top"] = add(extrude("Top plate", F["sk_top"], "#plate_t"))

    # Battery tray: 3 mm plate under the arms (the arm roots now cross the 90 x 44 footprint), hung from the
    # bottom plate on four printed bosses that fill the arm-thickness gap.
    sk = Sketch("Battery tray sketch", plane_q(F["pl_arm_bot"]))
    sk.rect(0, 0, 90, 44, w_expr="90 mm", h_expr="44 mm")
    for x, y in TRAY_HOLES:
        hole(sk, x, y, 3.2)
    for x in (-20, 20):                       # 20 mm strap slots
        sk.rect(x, 0, 3, 24)
    F["sk_tray"] = add(sk.json())
    F["tray"] = add(extrude("Battery tray", F["sk_tray"], "3 mm", down=True))
    trayq = f'qCreatedBy(makeId("{F["tray"]}"), EntityType.BODY)'
    sk = Sketch("Battery tray boss sketch", plane_q(F["pl_arm_bot"]))
    for x, y in TRAY_HOLES:
        o = hole(sk, x, y, 8)
        i = sk.circle(x, y, 3.2)
        sk.diameter(i, "3.2 mm")
        sk.con("CONCENTRIC", o, i)
    F["sk_boss"] = add(sk.json())
    F["boss"] = add(extrude("Battery tray bosses", F["sk_boss"], "#arm_t", op="ADD", scope=trayq))

    # GPS mast: flange + post + antenna pad, one part
    sk = Sketch("GPS mast flange sketch", plane_q(F["pl_top_top"]))
    sk.rect(MAST_X, 0, 12, 20)                # Y +/-10 leaves 2 mm to the rear stack nuts
    for x, y in MAST_HOLES:
        hole(sk, x, y, 3.2)
    F["sk_mast"] = add(sk.json())
    F["mast"] = add(extrude("GPS mast flange", F["sk_mast"], "3 mm"))
    mastq = f'qCreatedBy(makeId("{F["mast"]}"), EntityType.BODY)'
    sk = Sketch("GPS mast post sketch", plane_q(F["pl_mast"]))
    c = sk.circle(MAST_X, 0, 10)
    sk.diameter(c, "10 mm")
    F["sk_post"] = add(sk.json())
    F["post"] = add(extrude("GPS mast post", F["sk_post"], "#mast_h", op="ADD", scope=mastq))
    sk = Sketch("GPS antenna pad sketch", plane_q(F["pl_mast_top"]))
    sk.rect(MAST_X, 0, 30, 30, w_expr="#gps_pad", h_expr="#gps_pad")
    F["sk_pad"] = add(sk.json())
    F["pad"] = add(extrude("GPS antenna pad", F["sk_pad"], "2 mm", op="ADD", scope=mastq))

    # Prop discs (reference sketch only, used by the clearance check and the drawing)
    sk = Sketch("Prop discs", plane_q(F["pl_prop"]))
    for sx, sy in DIAG:
        c = sk.circle(sx * ARM_LEN / R2, sy * ARM_LEN / R2, 76.2)
        sk.diameter(c, "#prop_d")
        sk.dim(f"{c}.center", None, "#arm_length / sqrt(2)", "HORIZONTAL", origin_second=True)
        sk.dim(f"{c}.center", None, "#arm_length / sqrt(2)", "VERTICAL", origin_second=True)
    F["props"] = add(sk.json())
    return F


# part name, feature key, material/description; pattern features own the copies
PARTS = {
    "bot": ("Bottom plate", "Carbon fibre 3K, 2 mm"),
    "top": ("Top plate", "Carbon fibre 3K, 2 mm"),
    "arm": ("Arm", "Carbon fibre 3K, 4 mm"),
    "arm_pat": ("Arm", "Carbon fibre 3K, 4 mm"),
    "mm": ("Motor mount", "TPU 95A, printed"),
    "mm_pat": ("Motor mount", "TPU 95A, printed"),
    "so": ("Stack column M3x25", "Aluminium 6061, 5 mm round"),
    "tray": ("Battery tray", "PETG, printed"),
    "mast": ("GPS mast", "PETG, printed"),
}
