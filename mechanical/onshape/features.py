"""Builders for Onshape feature JSON (BTM* serialization). Only what frame.py uses."""
import math

TOP, FRONT, RIGHT, ORIGIN = "JDC", "JCC", "JEC", "IB"


def q_ids(*ids):
    return {"btType": "BTMIndividualQuery-138", "deterministicIds": list(ids)}


def q_fs(expr):
    """Query written as FeatureScript, e.g. 'qCreatedBy(makeId("Fabc"), EntityType.BODY)'."""
    return {"btType": "BTMIndividualQuery-138", "queryString": f"query = {expr};"}


def P_q(pid, *queries):
    return {"btType": "BTMParameterQueryList-148", "parameterId": pid, "queries": list(queries)}


def P_qty(pid, expr):
    return {"btType": "BTMParameterQuantity-147", "parameterId": pid, "expression": str(expr), "isInteger": False}


def P_enum(pid, enum, value):
    return {"btType": "BTMParameterEnum-145", "parameterId": pid, "enumName": enum, "value": value}


def P_bool(pid, v):
    return {"btType": "BTMParameterBoolean-144", "parameterId": pid, "value": bool(v)}


def P_str(pid, v):
    return {"btType": "BTMParameterString-149", "parameterId": pid, "value": v}


def feature(ftype, name, params, bt="BTMFeature-134"):
    return {"btType": bt, "featureType": ftype, "name": name, "parameters": params, "suppressed": False}


def variable(name, expr, kind="LENGTH", desc=""):
    val = {"LENGTH": "lengthValue", "ANGLE": "angleValue", "NUMBER": "numberValue", "ANY": "anyValue"}[kind]
    return feature("assignVariable", f"Variable {name}", [
        P_enum("mode", "VariableMode", "ASSIGNED"),
        P_enum("variableType", "VariableType", kind),
        P_str("name", name), P_qty(val, expr), P_str("description", desc)])


def offset_plane(name, offset_expr, base=TOP, below=False):
    """below=True offsets in -normal (the offset itself must be positive)."""
    return feature("cPlane", name, [P_q("entities", q_ids(base)), P_enum("cplaneType", "CPlaneType", "OFFSET"),
                                    P_qty("offset", offset_expr), P_bool("oppositeDirection", below),
                                    P_qty("width", "150 mm"), P_qty("height", "150 mm")])


def extrude(name, sketch_fid, depth, op="NEW", down=False, scope=None, through=False):
    p = [P_enum("bodyType", "ExtendedToolBodyType", "SOLID"), P_enum("operationType", "NewBodyOperationType", op),
         P_q("entities", q_fs(f'qSketchRegion(makeId("{sketch_fid}"), true)')),
         P_enum("endBound", "BoundingType", "THROUGH_ALL" if through else "BLIND"),
         P_qty("depth", depth), P_bool("oppositeDirection", down)]
    if scope:
        p += [P_bool("defaultScope", False), P_q("booleanScope", q_fs(scope))]
    return feature("extrude", name, p)


def boolean(name, op, tools, targets=None):
    p = [P_enum("operationType", "BooleanOperationType", op), P_q("tools", q_fs(tools))]
    if targets:
        p.append(P_q("targets", q_fs(targets)))
    return feature("booleanBodies", name, p)


def circular_pattern(name, bodies, axis, count, angle="360 deg"):
    return feature("circularPattern", name, [
        P_enum("patternType", "PatternType", "PART"), P_q("entities", q_fs(bodies)), P_q("axis", q_fs(axis)),
        P_qty("angle", angle), P_qty("instanceCount", count), P_bool("equalSpace", True),
        P_enum("operationType", "NewBodyOperationType", "NEW")])


def rotate(name, bodies, axis, angle):
    return feature("transform", name, [
        P_q("entities", q_fs(bodies)), P_enum("transformType", "TransformType", "ROTATION"),
        P_q("transformAxis", q_fs(axis)), P_qty("angle", angle),
        P_bool("oppositeDirection", False), P_bool("makeCopy", False)])  # both required, else REGEN_ERROR


def mate_connector(name, owner_q, x, y, z, rot_z="0 deg"):
    """Mate connector at the part studio origin shifted by (x, y, z) expressions, Z up; owned by a part."""
    return feature("mateConnector", name, [
        P_enum("originType", "OriginCreationType", "ON_ENTITY"),
        P_enum("entityInferenceType", "EntityInferenceType", "POINT"),
        P_q("originQuery", q_ids(ORIGIN)),
        P_bool("transform", True), P_qty("translationX", x), P_qty("translationY", y), P_qty("translationZ", z),
        P_enum("rotationType", "RotationType", "ABOUT_Z"), P_qty("rotation", rot_z),
        P_bool("requireOwnerPart", True), P_q("ownerPart", q_fs(owner_q))])


class Sketch:
    """Sketch with entities placed at their nominal positions (mm) plus constraints that tie the
    driving dimensions to variables, so changing a variable re-solves the sketch."""

    def __init__(self, name, plane=TOP):
        self.name, self.plane, self.ents, self.cons, self.n = name, plane, [], [], 0

    def _id(self, p):
        self.n += 1
        return f"{p}{self.n}"

    def line(self, x1, y1, x2, y2, construction=False):
        i = self._id("l")
        L = math.hypot(x2 - x1, y2 - y1)
        self.ents.append({"btType": "BTMSketchCurveSegment-155", "entityId": i, "isConstruction": construction,
                          "startPointId": f"{i}.start", "endPointId": f"{i}.end", "startParam": 0.0, "endParam": L / 1000,
                          "geometry": {"btType": "BTCurveGeometryLine-117", "pntX": x1 / 1000, "pntY": y1 / 1000,
                                       "dirX": (x2 - x1) / L, "dirY": (y2 - y1) / L}})
        return i

    def circle(self, x, y, d, construction=False):
        i = self._id("c")
        self.ents.append({"btType": "BTMSketchCurve-4", "entityId": i, "isConstruction": construction, "centerId": f"{i}.center",
                          "geometry": {"btType": "BTCurveGeometryCircle-115", "radius": d / 2000, "xCenter": x / 1000,
                                       "yCenter": y / 1000, "xDir": 1, "yDir": 0, "clockwise": False}})
        return i

    def point(self, x, y):
        i = self._id("p")
        self.ents.append({"btType": "BTMSketchPoint-158", "entityId": i, "x": x / 1000, "y": y / 1000, "isConstruction": True})
        return i

    def polyline(self, pts, closed=True):
        """Lines through pts, ends made coincident; returns line ids."""
        ids = [self.line(*pts[k], *pts[(k + 1) % len(pts)]) for k in range(len(pts) if closed else len(pts) - 1)]
        for k in range(len(ids) - (0 if closed else 1)):
            self.con("COINCIDENT", f"{ids[k]}.end", f"{ids[(k + 1) % len(ids)]}.start")
        return ids

    def rect(self, cx, cy, w, h, w_expr=None, h_expr=None):
        """Axis-aligned rectangle centered on (cx, cy); optional width/height expressions."""
        a, b = w / 2, h / 2
        ids = self.polyline([(cx - a, cy - b), (cx + a, cy - b), (cx + a, cy + b), (cx - a, cy + b)])
        self.con("HORIZONTAL", ids[0]); self.con("HORIZONTAL", ids[2]); self.con("VERTICAL", ids[1]); self.con("VERTICAL", ids[3])
        if w_expr:
            self.dim(ids[1], ids[3], w_expr)
        if h_expr:
            self.dim(ids[0], ids[2], h_expr)
        return ids

    def con(self, ctype, first, second=None, extra=()):
        p = [P_str("localFirst", first)]
        if second is not None:
            p.append(P_str("localSecond", second))
        self.cons.append({"btType": "BTMSketchConstraint-2", "constraintType": ctype, "entityId": self._id("k"),
                          "parameters": p + list(extra)})

    def con_origin(self, ctype, first):
        """Constraint between a local entity/point and the part studio origin."""
        self.cons.append({"btType": "BTMSketchConstraint-2", "constraintType": ctype, "entityId": self._id("k"),
                          "parameters": [P_str("localFirst", first), P_q("externalSecond", q_ids(ORIGIN))]})

    def dim(self, first, second, expr, direction="MINIMUM", origin_second=False):
        p = [P_str("localFirst", first)]
        p.append(P_q("externalSecond", q_ids(ORIGIN)) if origin_second else P_str("localSecond", second))
        p += [P_enum("direction", "DimensionDirection", direction), P_qty("length", expr),
              P_qty("labelDistance", "0.01 m"), P_qty("labelAngle", "0 rad")]
        self.cons.append({"btType": "BTMSketchConstraint-2", "constraintType": "DISTANCE", "entityId": self._id("k"), "parameters": p})

    def diameter(self, circ, expr):
        self.cons.append({"btType": "BTMSketchConstraint-2", "constraintType": "DIAMETER", "entityId": self._id("k"),
                          "parameters": [P_str("localFirst", circ), P_qty("length", expr),
                                         P_qty("labelAngle", "0.5 rad"), P_qty("labelRatio", "0.5")]})

    def json(self):
        return {"btType": "BTMSketch-151", "featureType": "newSketch", "name": self.name, "suppressed": False,
                "parameters": [P_q("sketchPlane", q_ids(self.plane) if len(self.plane) <= 4 else q_fs(self.plane))],
                "entities": self.ents, "constraints": self.cons}
