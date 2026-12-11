#!/usr/bin/env bash
# Fails (non-zero) if the schematic has any ERC error. Warnings do not fail it.
set -euo pipefail
cd "$(dirname "$0")/kicad"
kicad-cli sch erc --severity-error --exit-code-violations --format report \
  -o /tmp/fc-erc-errors.rpt flight-controller.kicad_sch
