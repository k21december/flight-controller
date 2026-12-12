#!/usr/bin/env bash
# One command for every local check: desktop build, unit/sim/replay tests,
# the closed-loop sim assert, the ESP32-S3 compile (never flashes), ERC and DRC.
# Exits non-zero if any step fails. A step is SKIP only when its tool is missing.
set -euo pipefail
cd "$(dirname "$0")/.."

names=()
results=()
failed=0

run() {  # run <name> <command...>
    local name=$1; shift
    echo "==> $name: $*"
    if "$@"; then
        results+=(PASS)
    else
        results+=(FAIL)
        failed=1
    fi
    names+=("$name")
}

skip() {  # skip <name> <reason>
    echo "==> $1: SKIP ($2)"
    names+=("$1")
    results+=("SKIP")
}

run build bash -c 'cmake -S . -B build -DCMAKE_BUILD_TYPE=Release && cmake --build build -j'
run ctest ctest --test-dir build --output-on-failure
run sim ./build/fc_sim --assert

if command -v pio >/dev/null 2>&1; then
    run pio pio run -e esp32-s3-devkitc-1   # compile only; no upload target is invoked
else
    skip pio "pio not on PATH; install with: pip install platformio"
fi

if command -v kicad-cli >/dev/null 2>&1; then
    run erc bash hardware/check_erc.sh
    run drc bash hardware/check_drc.sh
else
    skip erc "kicad-cli not on PATH"
    skip drc "kicad-cli not on PATH"
fi

echo
printf '%-8s %s\n' STEP RESULT
printf '%-8s %s\n' ---- ------
for i in "${!names[@]}"; do
    printf '%-8s %s\n' "${names[$i]}" "${results[$i]}"
done
exit "$failed"
