#!/usr/bin/env bash
# Rev B frame gate: Onshape geometry/mass/T-W check, then README quotes the report's T/W and AUW exactly.
set -euo pipefail
cd "$(dirname "$0")/.."
python3 mechanical/onshape/check_revb.py
python3 - <<'PY'
import json
r = json.load(open("mechanical/revb-report.json"))
md = open("mechanical/README.md").read()
tw, auw = f"{r['tw']:.2f}", f"{r['mass']['auw_g']:.1f}"
assert r["pass"], r["fails"]
assert tw in md, f"README missing T/W {tw}"
assert auw in md, f"README missing AUW {auw}"
print(f"README quotes T/W {tw} and AUW {auw} g: OK")
PY
