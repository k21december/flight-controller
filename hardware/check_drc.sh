#!/usr/bin/env bash
# Fails (non-zero) if the PCB has any DRC error or unconnected pad.
# Warnings are reported in hardware/kicad/drc.rpt but do not fail this check.
set -euo pipefail
cd "$(dirname "$0")/kicad"
kicad-cli pcb drc --severity-error --exit-code-violations \
  --format report -o /tmp/check_drc.rpt flight-controller.kicad_pcb
echo "DRC clean: 0 errors, 0 unconnected"
