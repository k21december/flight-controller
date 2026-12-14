# Audit 2026-12-14

On track: yes

All three Rev B phases have real artifacts: 0/0/0 DRC report, Gerbers, measured Onshape report, docs gates. But the sim still models a different, heavier vehicle.

- Sim plant isn't Rev B: VehicleConfig is still 0.60 kg, 90 mm arm, thrust_max 4.2 N/motor (a 1404 makes 2.40 N). The README and website quote sim RMS metrics next to Rev B's 233.6 g / T/W 4.19. This is disclosed as an open item, but it's the easiest interview question to get caught on.
- Website page lives in ../website, outside this repo. Its numbers match revb-report.json (4.19, 233.6, 36x36), but I didn't confirm it is committed.
- I couldn't re-run check_revb.sh or the Onshape check here because permission was denied. Pass status rests on drc.rpt (0/0/0, 2026-12-13) and revb-report.json (pass: true, fails: []).
- Power-path limits in DESIGN_REVIEW (TPS62160 VIN, L1 Isat) are marked (mem)/(lib), meaning no datasheet was opened. All MPNs are still VERIFY.
- 117 g of the 233.6 g AUW is estimates, and 245 gf is static bench thrust at 8 V. Real T/W will be lower. The docs say so.
- CI workflow has never run on GitHub. Untracked PLAN_REVIEW.md and comprehension_report.md are in the working tree.
