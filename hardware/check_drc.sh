#!/usr/bin/env bash
# Fails (non-zero) on any DRC error, any unconnected item or any schematic-parity issue.
# Warnings do not fail it. Full report (all severities): hardware/kicad/drc.rpt.
set -euo pipefail
cd "$(dirname "$0")/kicad"
json=$(mktemp --suffix=.json)
trap 'rm -f "$json"' EXIT
kicad-cli pcb drc --schematic-parity --severity-error --format json \
  -o "$json" flight-controller.kicad_pcb >/dev/null
python3 - "$json" <<'EOF'
import json, sys
r = json.load(open(sys.argv[1]))
bad = {k: r.get(k, []) for k in ("violations", "unconnected_items", "schematic_parity")}
for k, items in bad.items():
    for v in items:
        locs = "; ".join(i["description"] for i in v.get("items", []))
        print(f"{k}: {v['type']}: {v['description']} [{locs}]")
if any(bad.values()):
    sys.exit("DRC FAILED: " + ", ".join(f"{len(v)} {k}" for k, v in bad.items()))
print("DRC clean: 0 errors, 0 unconnected, 0 parity issues")
EOF
