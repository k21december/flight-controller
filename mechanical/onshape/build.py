"""Build the frame Part Studio. Run from mechanical/onshape:
  python3 build.py --reuse --rebuild   delete every feature in doc.json's Part Studio and rebuild it from frame.py
                                       (same document, so named versions such as 'Rev A' keep the old geometry)
  python3 build.py --all               new document, then build
"""
import json, sys, urllib.parse as up
from client import Onshape
import frame

STATE = "doc.json"
c = Onshape()


def fs_eval(did, wid, eid, script):
    r = c.post(f"/partstudios/d/{did}/w/{wid}/e/{eid}/featurescript", {"script": script})
    return r.get("result"), r.get("notices")


def unwrap(v):
    """BTFSValue JSON -> python."""
    if isinstance(v, dict):
        t = v.get("btType", "")
        if t.endswith("BTFSValueArray"):
            return [unwrap(x) for x in v["value"]]
        if t.endswith("BTFSValueMap"):
            return {unwrap(e["key"]): unwrap(e["value"]) for e in v["value"]}
        if "value" in v:
            return v["value"]
    return v


def feature_errors(did, wid, eid):
    fx = c.get(f"/partstudios/d/{did}/w/{wid}/e/{eid}/features")
    bad = {k: s["featureStatus"] for k, s in fx["featureStates"].items() if s["featureStatus"] != "OK"}
    names = {f["featureId"]: f["name"] for f in fx["features"]}
    return {names.get(k, k): v for k, v in bad.items()}, len(fx["features"])


def new_doc():
    d = c.post("/documents", {"name": "Quadcopter frame, 3-inch 2S (ESP32-S3 FC)", "isPublic": False,
                              "description": "Parametric frame built through the Onshape REST API from mechanical/onshape/build.py"})
    did, wid = d["id"], d["defaultWorkspace"]["id"]
    els = c.get(f"/documents/d/{did}/w/{wid}/elements")
    ps = [e for e in els if e["elementType"] == "PARTSTUDIO"][0]["id"]
    st = {"did": did, "wid": wid, "ps": ps}
    json.dump(st, open(STATE, "w"), indent=1)
    return st


def build_frame(st):
    did, wid, ps = st["did"], st["wid"], st["ps"]
    base = f"/partstudios/d/{did}/w/{wid}/e/{ps}"

    def add(f):
        r = c.post(base + "/features", {"feature": f})
        fid, status = r["feature"]["featureId"], r["featureState"]["featureStatus"]
        print(f"  {status:5} {f['name']}")
        if status != "OK":
            err, _ = fs_eval(did, wid, ps, f'function(context is Context, queries is map) {{ return [getFeatureError(context, makeId("{fid}")), getFeatureWarning(context, makeId("{fid}"))]; }}')
            raise SystemExit(f"feature {f['name']} failed: {unwrap(err)}")
        return fid

    st["F"] = frame.build(add)
    json.dump(st, open(STATE, "w"), indent=1)


if __name__ == "__main__":
    if "--fresh" in sys.argv:  # move the previous build to the Onshape trash
        try:
            c.delete(f"/documents/{json.load(open(STATE))['did']}")
        except Exception as e:
            print("no previous doc deleted:", e)
    st = json.load(open(STATE)) if "--reuse" in sys.argv else new_doc()
    print("document", st["did"])
    if "--rebuild" in sys.argv:
        fx = c.get(f"/partstudios/d/{st['did']}/w/{st['wid']}/e/{st['ps']}/features")["features"]
        for f in reversed(fx):  # last first, so nothing is left referencing a deleted feature
            c.delete(f"/partstudios/d/{st['did']}/w/{st['wid']}/e/{st['ps']}/features/featureid/{f['featureId']}")
        print(f"deleted {len(fx)} features")
    if "--frame" in sys.argv or "--all" in sys.argv or "--rebuild" in sys.argv:
        build_frame(st)
        print("errors:", feature_errors(st["did"], st["wid"], st["ps"]))
