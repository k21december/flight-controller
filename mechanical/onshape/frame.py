"""Frame Part Studio: variables, named sketches and features, built through the Onshape REST API.

Axes: X forward, Y left, Z up. Z = 0 is the underside of the bottom plate (= top face of the arms).
Every number here is sized in mechanical/README.md.
"""
import math
from features import (Sketch, variable, offset_plane, extrude, rotate, circular_pattern, FRONT, TOP)

R2 = math.sqrt(2)

VARS = [  # name, expression, kind, description
    ("arm_length", "127.3 mm", "LENGTH", "Frame centre to motor axis, along the arm (90 mm per axis = VehicleConfig.arm_m)"),
    ("prop_d", "3 in", "LENGTH", "Propeller diameter (3-inch class)"),
    ("plate_t", "2 mm", "LENGTH", "Top and bottom plate thickness (carbon)"),
    ("standoff_h", "25 mm", "LENGTH", "Frame standoff height between plates"),
    ("arm_t", "4 mm", "LENGTH", "Arm thickness (carbon)"),
    ("arm_w", "12 mm", "LENGTH", "Arm width"),
    ("mount_d", "22 mm", "LENGTH", "Motor mount pad diameter"),
    ("mount_t", "2 mm", "LENGTH", "Motor mount pad thickness"),
    ("motor_bolt", "12 mm", "LENGTH", "Motor bolt square, M2 (1507 class)"),
    ("motor_h", "16 mm", "LENGTH", "Motor base to prop hub plane"),
    ("plate_l", "140 mm", "LENGTH", "Plate length along X (board is 124 mm)"),
    ("plate_w", "108 mm", "LENGTH", "Plate width along Y (board is 84 mm)"),
    ("board_standoff_h", "8 mm", "LENGTH", "M2 nylon standoff under the flight controller"),
    ("mast_h", "60 mm", "LENGTH", "GPS mast post height above its flange"),
]

# Flight-controller mounting holes, from hardware/kicad (H1..H4 at KiCad (6,8) (78,8) (6,100) (78,96),
# board 84 x 124, mapped X = 62 - ky, Y = 42 - kx so the ESP32 antenna end faces forward).
BOARD_HOLES = [(54, 36), (54, -36), (-38, 36), (-34, -36)]
ARM_ROOT, ARM_BOLT_IN, ARM_BOLT_OUT = 57.0, 61.0, 69.0     # radial stations along each arm
STANDOFF_XY = ARM_BOLT_OUT / R2                            # 48.79 mm: frame standoff sits on the outer arm bolt
TRAY_HOLES = [(40, 18), (40, -18), (-40, 18), (-40, -18)]
MAST_X, MAST_HOLES = -55.0, [(-55.0, 9.0), (-55.0, -9.0)]
DIAG = [(1, 1), (1, -1), (-1, 1), (-1, -1)]


def plane_q(fid):
    return f'qCreatedBy(makeId("{fid}"), EntityType.FACE)'


def plate_outline(sk, L=140, W=108, ch=14):
    a, b = L / 2, W / 2
    pts = [(a, -b + ch), (a, b - ch), (a - ch, b), (-a + ch, b), (-a, b - ch), (-a, -b + ch), (-a + ch, -b), (a - ch, -b)]
    ids = sk.polyline(pts)
    for k in (0, 4):
        sk.con("VERTICAL", ids[k])
    for k in (2, 6):
        sk.con("HORIZONTAL", ids[k])
    sk.dim(ids[0], None, "#plate_l / 2", "HORIZONTAL", origin_second=True)
    sk.dim(ids[4], None, "#plate_l / 2", "HORIZONTAL", origin_second=True)
    sk.dim(ids[2], None, "#plate_w / 2", "VERTICAL", origin_second=True)
    sk.dim(ids[6], None, "#plate_w / 2", "VERTICAL", origin_second=True)
    for k in (2, 4, 6):  # equal chamfers keep the outline symmetric when L or W change
        sk.con("EQUAL", ids[k + 1], ids[1])


def hole(sk, x, y, d, dims=False):
    c = sk.circle(x, y, d)
    sk.diameter(c, f"{d} mm")
    if dims:
        sk.dim(f"{c}.center", None, f"{abs(x)} mm", "HORIZONTAL", origin_second=True)
        if y:
            sk.dim(f"{c}.center", None, f"{abs(y)} mm", "VERTICAL", origin_second=True)
        else:
            sk.con_origin("HORIZONTAL", f"{c}.center")
    return c


def tip_point(sk):
    """Construction point at the motor axis on +X, driven by #arm_length."""
    p = sk.point(127.3, 0)
    sk.con_origin("HORIZONTAL", p)
    sk.dim(p, None, "#arm_length", "HORIZONTAL", origin_second=True)
    return p


def motor_holes(sk, p, x0):
    """M2 motor bolt square plus a 5 mm shaft/circlip relief, all located from the tip point."""
    for sx, sy in [(1, 1), (1, -1), (-1, 1), (-1, -1)]:
        c = sk.circle(x0 + 6 * sx, 6 * sy, 2.2)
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

    # Bottom plate
    sk = Sketch("Bottom plate sketch")
    plate_outline(sk)
    for sx, sy in DIAG:
        for r in (ARM_BOLT_IN, ARM_BOLT_OUT):
            hole(sk, sx * r / R2, sy * r / R2, 3.2)
    for x, y in TRAY_HOLES:
        hole(sk, x, y, 3.2)
    for x, y in BOARD_HOLES:
        hole(sk, x, y, 2.2, dims=True)
    F["sk_bot"] = add(sk.json())
    F["bot"] = add(extrude("Bottom plate", F["sk_bot"], "#plate_t"))

    # Arms: one along +X, rotated 45 deg, patterned x4
    sk = Sketch("Arm sketch")
    p = tip_point(sk)
    ids = sk.rect((ARM_ROOT + 127.3) / 2, 0, 127.3 - ARM_ROOT, 12, h_expr="#arm_w")
    sk.con("COINCIDENT", p, ids[1])                      # rectangle ends at the motor axis
    sk.dim(ids[3], None, f"{ARM_ROOT} mm", "HORIZONTAL", origin_second=True)
    sk.dim(ids[2], None, "#arm_w / 2", "VERTICAL", origin_second=True)  # keeps the arm centred on its axis
    pad = sk.circle(127.3, 0, 22)
    sk.diameter(pad, "#mount_d")
    sk.con("COINCIDENT", f"{pad}.center", p)
    for r in (ARM_BOLT_IN, ARM_BOLT_OUT):
        hole(sk, r, 0, 3.2, dims=True)
    motor_holes(sk, p, 127.3)
    F["sk_arm"] = add(sk.json())
    F["arm"] = add(extrude("Arm", F["sk_arm"], "#arm_t", down=True))
    armq = f'qCreatedBy(makeId("{F["arm"]}"), EntityType.BODY)'
    F["arm_rot"] = add(rotate("Arm to X layout", armq, zq, "45 deg"))
    F["arm_pat"] = add(circular_pattern("Arm pattern", armq, zq, 4))

    # Motor mounts
    sk = Sketch("Motor mount sketch")
    p = tip_point(sk)
    pad = sk.circle(127.3, 0, 22)
    sk.diameter(pad, "#mount_d")
    sk.con("COINCIDENT", f"{pad}.center", p)
    motor_holes(sk, p, 127.3)
    F["sk_mm"] = add(sk.json())
    F["mm"] = add(extrude("Motor mount", F["sk_mm"], "#mount_t"))
    mmq = f'qCreatedBy(makeId("{F["mm"]}"), EntityType.BODY)'
    F["mm_rot"] = add(rotate("Motor mount to X layout", mmq, zq, "45 deg"))
    F["mm_pat"] = add(circular_pattern("Motor mount pattern", mmq, zq, 4))

    # Frame standoffs (M3 female-female, 5 mm round)
    sk = Sketch("Frame standoff sketch", plane_q(F["pl_bot_top"]))
    for sx, sy in DIAG:
        o = sk.circle(sx * STANDOFF_XY, sy * STANDOFF_XY, 5)
        sk.diameter(o, "5 mm")
        i = sk.circle(sx * STANDOFF_XY, sy * STANDOFF_XY, 2.5)
        sk.diameter(i, "2.5 mm")
        sk.con("CONCENTRIC", o, i)
    F["sk_so"] = add(sk.json())
    F["so"] = add(extrude("Frame standoffs", F["sk_so"], "#standoff_h"))

    # Board standoffs (M2 nylon female-female, 4 mm round) on the board's real holes
    sk = Sketch("Board standoff sketch", plane_q(F["pl_bot_top"]))
    for x, y in BOARD_HOLES:
        o = hole(sk, x, y, 4, dims=True)
        i = sk.circle(x, y, 1.6)
        sk.diameter(i, "1.6 mm")
        sk.con("CONCENTRIC", o, i)
    F["sk_bso"] = add(sk.json())
    F["bso"] = add(extrude("Board standoffs", F["sk_bso"], "#board_standoff_h"))

    # Top plate
    sk = Sketch("Top plate sketch", plane_q(F["pl_top"]))
    plate_outline(sk)
    for sx, sy in DIAG:
        hole(sk, sx * STANDOFF_XY, sy * STANDOFF_XY, 3.2)
    for x, y in MAST_HOLES:
        hole(sk, x, y, 3.2)
    ids = sk.rect(20, 0, 50, 40)            # access window over the ESP32/IMU area for USB and buttons
    F["sk_top"] = add(sk.json())
    F["top"] = add(extrude("Top plate", F["sk_top"], "#plate_t"))

    # Battery tray (under the bottom plate, between the arms; same depth as the arms)
    sk = Sketch("Battery tray sketch")
    sk.rect(0, 0, 90, 44, w_expr="90 mm", h_expr="44 mm")
    for x, y in TRAY_HOLES:
        hole(sk, x, y, 3.2)
    for x in (-20, 20):                       # 20 mm strap slots
        sk.rect(x, 0, 3, 24)
    F["sk_tray"] = add(sk.json())
    F["tray"] = add(extrude("Battery tray", F["sk_tray"], "#arm_t", down=True))

    # GPS mast: flange + post + antenna pad, one part
    sk = Sketch("GPS mast flange sketch", plane_q(F["pl_top_top"]))
    sk.rect(MAST_X, 0, 14, 28)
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
    sk.rect(MAST_X, 0, 30, 30, w_expr="30 mm", h_expr="30 mm")
    F["sk_pad"] = add(sk.json())
    F["pad"] = add(extrude("GPS antenna pad", F["sk_pad"], "2 mm", op="ADD", scope=mastq))

    # Prop discs (reference sketch only, used by the clearance check and the drawing)
    sk = Sketch("Prop discs", plane_q(F["pl_prop"]))
    for sx, sy in DIAG:
        c = sk.circle(sx * 90, sy * 90, 76.2)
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
    "so": ("Standoff M3x25 F-F", "Aluminium 6061, 5 mm round"),
    "bso": ("Standoff M2x8 F-F", "Nylon 6/6"),
    "tray": ("Battery tray", "PETG, printed"),
    "mast": ("GPS mast", "PETG, printed"),
}
