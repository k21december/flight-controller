#!/usr/bin/env bash
# Regenerates every fab output from the KiCad sources: Gerbers, Excellon drill + maps,
# pick-and-place, BOM (hardware/out/) and top/bottom renders (hardware/kicad/renders/).
# Run after any board change; hardware/check_revb.sh fails if outputs are older than the PCB.
set -euo pipefail
cd "$(dirname "$0")"
PCB=kicad/flight-controller.kicad_pcb
SCH=kicad/flight-controller.kicad_sch
rm -f out/flight-controller-* out/bom.csv   # no stale files from an older revision
kicad-cli pcb export gerbers --subtract-soldermask -o out/ \
  --layers F.Cu,B.Cu,F.Mask,B.Mask,F.Paste,B.Paste,F.Silkscreen,B.Silkscreen,Edge.Cuts "$PCB"
kicad-cli pcb export drill --format excellon --excellon-separate-th \
  --generate-map --map-format gerberx2 -o out/ "$PCB"
kicad-cli pcb export pos --format csv --units mm --side both --exclude-dnp \
  -o out/flight-controller-pos.csv "$PCB"
kicad-cli sch export bom --fields 'Reference,${QUANTITY},Value,Footprint,MPN' \
  --labels 'Refs,Qty,Value,Footprint,MPN' --group-by Value,Footprint,MPN \
  --ref-range-delimiter '' --exclude-dnp -o out/bom.csv "$SCH"
sed -i '/MountingHole/d' out/bom.csv   # holes are drilled, not bought
for side in top bottom; do
  kicad-cli pcb render --side "$side" --quality high -w 1200 -h 1200 \
    -o "kicad/renders/pcb-$side.png" "$PCB"
done
echo "fab outputs written to hardware/out/, renders to hardware/kicad/renders/"
