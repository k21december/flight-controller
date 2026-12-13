#!/usr/bin/env bash
# Rev B board gate (phase 2: routed). Run from the repo root:  bash hardware/check_revb.sh
# Layout + ERC, DRC (0 errors / unconnected / parity), fab outputs fresh and <= 36 x 36 mm,
# design review states the counts, then the whole-repo check.
set -euo pipefail
cd "$(dirname "$0")/.."
PCB=hardware/kicad/flight-controller.kicad_pcb
OUT=hardware/out

bash hardware/check_revb_layout.sh
bash hardware/check_drc.sh

echo "==> fab outputs newer than the PCB (re-run: bash hardware/export_fab.sh)"
for f in "$OUT"/flight-controller-F_Cu.gtl "$OUT"/flight-controller-B_Cu.gbl \
         "$OUT"/flight-controller-Edge_Cuts.gm1 "$OUT"/flight-controller-PTH.drl; do
  [[ -f $f && $f -nt $PCB ]] || { echo "missing or older than the PCB: $f"; exit 1; }
done

echo "==> Edge_Cuts extent <= 36 x 36 mm"
python3 - "$OUT/flight-controller-Edge_Cuts.gm1" <<'EOF'
import re, sys
g = open(sys.argv[1]).read()
assert "%MOMM*%" in g, "Edge_Cuts Gerber is not in mm"
xi, xd, yi, yd = map(int, re.search(r"%FSLAX(\d)(\d)Y(\d)(\d)\*%", g).groups())
# shortcut: reads only X/Y endpoints of D01/D02 moves, fine for KiCad's line/arc outline; arcs
# bulging past their endpoints would be missed (the Rev B outline is a plain square).
ops = re.findall(r"^X(-?\d+)Y(-?\d+)D0[123]\*$", g, re.M)  # operation lines only, not %FS...%
xs = [int(x) / 10**xd for x, _ in ops]
ys = [int(y) / 10**yd for _, y in ops]
w, h = max(xs) - min(xs), max(ys) - min(ys)
print(f"Edge_Cuts extent {w:.3f} x {h:.3f} mm")
assert w > 30 and h > 30, "outline parse found nothing sensible"
assert w <= 36.0 + 1e-6 and h <= 36.0 + 1e-6, "board exceeds 36 x 36 mm"
EOF

echo "==> DESIGN_REVIEW.md states Rev B with 0 ERC and DRC errors"
DR=hardware/DESIGN_REVIEW.md
grep -q 'Rev B' "$DR"
grep -Eq '^[|] *ERC *[|][^|]*[|] *[*][*]0[*][*]' "$DR" || { echo "no ERC row with **0** errors"; exit 1; }
grep -Eq '^[|] *DRC *[|][^|]*[|] *[*][*]0[*][*]' "$DR" || { echo "no DRC row with **0** errors"; exit 1; }

bash scripts/check.sh
echo "Rev B checks passed"
