#!/usr/bin/env python3
"""Headless autoroute: pcbnew -> Specctra DSN -> Freerouting -> SES -> pcbnew.

Usage: python3 hardware/autoroute.py [--passes N]
Needs Java 25+ and hardware/tools/freerouting-2.6.0.jar (see README).
Net-class widths come from flight-controller.kicad_pro and travel into the DSN.
"""
import os, subprocess, sys
import pcbnew

HERE = os.path.dirname(os.path.abspath(__file__))
PCB = os.path.join(HERE, "kicad", "flight-controller.kicad_pcb")
JAR = os.path.join(HERE, "tools", "freerouting-2.6.0.jar")
JAVA = os.environ.get("JAVA", "/usr/lib/jvm/java-25-openjdk-amd64/bin/java")
DSN, SES = "/tmp/fc.dsn", "/tmp/fc.ses"
passes = sys.argv[sys.argv.index("--passes") + 1] if "--passes" in sys.argv else "100"

board = pcbnew.LoadBoard(PCB)
if not pcbnew.ExportSpecctraDSN(board, DSN):
    sys.exit("DSN export failed")

if os.path.exists(SES):
    os.remove(SES)
subprocess.run([JAVA, "-jar", JAR, "-de", DSN, "-do", SES, "-mp", passes,
                "--gui.enabled=false"], check=True)
if not os.path.exists(SES):
    sys.exit("Freerouting produced no SES")

if not pcbnew.ImportSpecctraSES(board, SES):
    sys.exit("SES import failed")
# SES import adds tracks only; refill pours so GND pads/vias connect through the zones.
pcbnew.ZONE_FILLER(board).Fill(board.Zones())
pcbnew.SaveBoard(PCB, board)
print("routed and saved", PCB)
