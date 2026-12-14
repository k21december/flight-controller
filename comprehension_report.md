# Stage 6: Comprehension Test — PLAN.md

Target: `PLAN.md` (FeatureRange 1..28, DetailedRange 29..94). Reviewer: `egm-comprehension`, document only, no Goldfish context, no standard applied.

## What this proposes

The plan is for a "Rev B" of a drone flight controller and frame. The current 84 × 124 mm board shrinks to 36 × 36 mm, with M3 holes on the standard 30.5 mm square, so off-the-shelf ESC stacks and frames fit. The GPS receiver (NEO-M8N), its U.FL connector and its 50 Ω RF trace come off the board and move to a module on a mast. That module connects through a latching 6-pin JST-GH cable in Pixhawk pin order. The parametric Onshape frame gets 75 mm arms, a 9×9 M2 pattern, a 30.5 stack mount and a GPS pad. A new read-only script measures the built geometry and writes a JSON report, and the README and a portfolio web page copy their numbers from that report. The work is split into four phases (schematic and placement; routing, DRC (design rule check) and Gerbers; frame and T/W; docs and website). Each phase goes to a scored AI coding "engine", and claude wins all four. Each phase's result is checked by a script rather than by the engine saying it is finished.

## How the existing system works, per this document

Rev A is a routed 2-layer 84 × 124 mm board with the GPS, U.FL and RF line on it. It had an open review item about RF trace geometry on a 2-layer stackup. The board is routed by a scripted pipeline: pcbnew, then Specctra DSN, then Freerouting running headless, then SES, then a zone refill. The frame has a 254.6 mm wheelbase. A Python script builds it through the Onshape REST API, with API keys taken from environment variables. A desk sizing study already estimates Rev B at about 238 g AUW and T/W about 4.1. There is firmware with a `thrust_max_n = 4.2` constant, and there are simulation metrics quoted in the README. The website lives in a separate local repo. Phases run through a pipeline that sends a prompt to an engine and then runs a check script. "free" has failed 3 of 3 times in a cost history, and claude has cost about $0.75–$4.61 per phase.

## Findings

No Blockers: every section could be paraphrased. Findings 2, 3 and 6 limit a new reader the most.

### 🟡 Major

1. **Lines 1–3, 21–27: the reason for Rev B is never stated.** The doc justifies 36 × 36 (fits the standard stack) but not the move from a 254.6 mm-wheelbase airframe to a 75 mm-arm one. Without the goal (cost, weight, portfolio, flight requirement), a reader can't weigh the Risks section.
2. **Lines 3, 91, 92: propulsion appears only in passing.** "The 1404" first appears in Risk 6; "245 gf at 8 V" (2S implied, never stated) only in Risk 5. 238 g and T/W 4.1 only work if you assume 4 × 245 gf. The Components list should name motor, prop and battery, and say that 9×9 M2 is the 1404 mount pattern.
3. **Lines 29–37, 83: the execution model is undefined.** "Engine", "the pipeline", "cost history", "DONE line", who writes "its prompt", what "free" is, and "plan credit" are never explained. One sentence on the orchestration would fix it.
4. **Lines 31–37: scoring is partly unexplained.** No scale per criterion. Several scores have no reason (lovable b=3, codex c=4, every "a", d=4 for codex and free in phase 3). Codex and claude both get b=2 for different reasons ("unknown" vs "known but billed"), so b doesn't measure one thing. Arithmetic checked: all 16 totals match 2a+b+c+d.
5. **Line 83: checks are vague.** The engine writes its own acceptance script to a spec that isn't in this doc. Only phase 3's (lines 26, 70) and part of phase 2's (lines 9–10, 89) can be pieced together. Phases 1 and 4 have no stated pass criteria; the "docs check" on line 26 is unnamed.
6. **Lines 23, 87: component inventory is incomplete.** Line 23 lists the on-board parts; Risk 1 then introduces four 3-pin motor headers and a 4-pin debug header. Replacing them with a JST-SH "ESC connector" implies a 4-in-1 ESC on the stack, which the doc never says.

### 🟢 Nit

7. **Lines 10, 16:** `check_revb.sh` (hardware DRC/parity) and `check_revb.py` (frame geometry) differ only by extension. Rename or annotate.
8. **Lines 12, 14:** how the mast and the GPS pad relate is unclear (frame part, bought module, or mounted on the pad?).
9. **Line 92:** firmware and "every sim metric in README" appear nowhere else; the simulator is only discoverable through this risk.
10. **Line 24:** "if I2C isn't wired on the MCU" is a fact that can be looked up in the current schematic and stated.
11. **Undefined references:** AUW and T/W (line 3); "Krishaan" (lines 31, 93) not introduced as owner; "the review" (24, 59) only named DESIGN_REVIEW.md at line 89; which part is the "0.5 mm-pitch LGA" (59, presumably the IMU); the BOM `VERIFY` placeholder (94); Rev B wheelbase never given and arm-length reference point not stated; "±15 g sensitivity" (91) doesn't say what is sensitive to what.
