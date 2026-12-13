#!/usr/bin/env bash
# Rev B docs gate: README and the website quote the frame report's T/W and AUW, no stale Rev A
# claims, the website builds, the flight-controller page has no horizontal scroll at 390 px,
# and the hardware gate still passes. Run from anywhere; it cd's to the repo root.
# Needs: ../website (Next.js), google-chrome, puppeteer-core in ~/tools/pagecheck.
set -euo pipefail
cd "$(dirname "$0")/.."
ROOT=$PWD
WEB=$ROOT/../website
PAGE=$WEB/src/app/work/flight-controller/page.tsx
DATA=$WEB/src/data/projects.ts
PAGECHECK=${PAGECHECK_DIR:-$HOME/tools/pagecheck}
fail() { echo "FAIL: $*" >&2; exit 1; }

# (a) numbers from the report
read -r TW AUW < <(python3 -c '
import json; r = json.load(open("mechanical/revb-report.json"))
print("%.2f %.1f" % (r["tw"], r["mass"]["auw_g"]))')
echo "report: T/W $TW, AUW $AUW g"
for n in "$TW" "$AUW"; do
  grep -qF "$n" README.md || fail "README.md does not quote $n"
  grep -qF "$n" "$PAGE" || grep -qF "$n" "$DATA" || fail "website page/projects.ts does not quote $n"
done

# (b) Rev B content present, stale Rev A claims only on lines that say Rev A
for w in "Rev B" "30.5" "36"; do grep -qF "$w" README.md || fail "README.md lacks '$w'"; done
stale=$(grep -nE '84 (x|×) 124|NEO-M8N.*on[ -]board|on[ -]board.*NEO-M8N' README.md | grep -v 'Rev A' || true)
[ -z "$stale" ] || fail "stale Rev A claim outside a Rev A line:"$'\n'"$stale"
echo "docs: OK"

# (c) build the site
(cd "$WEB" && npm run build) || fail "website build"

# (d) serve it and check the page at 390 x 844
[ -d "$PAGECHECK/node_modules/puppeteer-core" ] || fail "puppeteer-core missing: cd $PAGECHECK && npm i puppeteer-core"
PORT=$(python3 -c 'import socket; s=socket.socket(); s.bind(("127.0.0.1",0)); print(s.getsockname()[1])')
# setsid: npx forks the real server, so kill the whole process group on exit
(cd "$WEB" && exec setsid npx next start -p "$PORT" >/tmp/fc-next-start.log 2>&1) &
SERVER=$!
trap 'kill -- -"$SERVER" 2>/dev/null || true; wait "$SERVER" 2>/dev/null || true' EXIT
for _ in $(seq 60); do curl -sf "http://127.0.0.1:$PORT/work/flight-controller" >/dev/null && break; sleep 0.5; done
NODE_PATH=$PAGECHECK/node_modules node - "http://127.0.0.1:$PORT/work/flight-controller" "$TW" <<'EOF'
const puppeteer = require("puppeteer-core");
const [url, tw] = process.argv.slice(2);
(async () => {
  const browser = await puppeteer.launch({ executablePath: "/usr/bin/google-chrome", args: ["--no-sandbox"] });
  try {
    const page = await browser.newPage();
    await page.setViewport({ width: 390, height: 844, deviceScaleFactor: 1, isMobile: true, hasTouch: true });
    const res = await page.goto(url, { waitUntil: "networkidle0", timeout: 60000 });
    if (!res.ok()) throw new Error(`HTTP ${res.status()}`);
    // next/image lazy-loads: scroll the whole page so the screenshot shows every figure
    await page.evaluate(async () => {
      for (let y = 0; y < document.body.scrollHeight; y += 400) { window.scrollTo(0, y); await new Promise((r) => setTimeout(r, 50)); }
      window.scrollTo(0, 0);
    });
    await page.waitForNetworkIdle({ idleTime: 500, timeout: 30000 });
    const broken = await page.evaluate(() => [...document.images].filter((i) => !i.complete || i.naturalWidth === 0).map((i) => i.src));
    if (broken.length) throw new Error(`images not loaded: ${broken.join(", ")}`);
    await page.screenshot({ path: "/tmp/fc-page-390.png", fullPage: true });
    const r = await page.evaluate(() => ({
      sw: document.documentElement.scrollWidth, iw: window.innerWidth, text: document.body.innerText,
    }));
    console.log(`page: scrollWidth ${r.sw}, innerWidth ${r.iw}, screenshot /tmp/fc-page-390.png`);
    if (r.sw > r.iw) throw new Error(`horizontal scroll: ${r.sw} > ${r.iw}`);
    if (!r.text.includes(tw)) throw new Error(`page text lacks T/W ${tw}`);
  } finally { await browser.close(); }
})().catch((e) => { console.error("FAIL:", e.message); process.exit(1); });
EOF
echo "page: OK"

# (e) hardware gate
bash hardware/check_revb.sh
echo "check_revb_docs: PASS"
