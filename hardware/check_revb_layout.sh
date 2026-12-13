#!/usr/bin/env bash
# Rev B layout gate (phase 1: placement, unrouted). Run from the repo root.
# (a) ERC 0 errors, (b) board geometry via pcbnew, (c) DRC with schematic
# parity: no parity issues and no courtyard/keepout/hole/edge violations.
# Unconnected items are allowed until routing (phase 2).
set -euo pipefail
cd "$(dirname "$0")/.."

PCB=hardware/kicad/flight-controller.kicad_pcb
PY=hardware/check_revb_layout.py

echo "==> ERC"
bash hardware/check_erc.sh

echo "==> board geometry"
python3 "$PY" board "$PCB" 2> >(grep -v 'swig/python detected a memory leak' >&2)

echo "==> negative self-test (hole moved 1 mm must fail)"
python3 "$PY" selftest "$PCB" 2> >(grep -v 'swig/python detected a memory leak' >&2)

echo "==> DRC with schematic parity"
json=$(mktemp --suffix=.json)
trap 'rm -f "$json"' EXIT
kicad-cli pcb drc --schematic-parity --format json -o "$json" "$PCB" >/dev/null
python3 "$PY" drc "$json"

echo "Rev B layout checks passed"
