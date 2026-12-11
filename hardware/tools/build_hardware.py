#!/usr/bin/env python3
# WARNING: generated revision A only. Do NOT re-run: it would overwrite the reviewed KiCad edits (KiCad files are the source of truth).
"""Generate the KiCad 9 schematic for the new flight-controller design.

Symbols come from the KiCad 9 libraries installed on the machine. The
ICM-42688-P symbol is local because that part is not in the 9.0.9 library.
The script writes hardware/kicad/flight-controller.kicad_sch.
"""

from __future__ import annotations

import math
import uuid
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / "hardware" / "kicad"
LIB = Path("/usr/share/kicad/symbols")
PROJECT = "flight-controller"


def uid() -> str:
    return str(uuid.uuid4())


def extract_symbol(text: str, name: str) -> str:
    token = f'(symbol "{name}"'
    idx = text.find("\n\t" + token)
    if idx < 0:
        raise SystemExit(f"symbol {name} not found")
    idx += 1
    depth = 0
    for i in range(idx, len(text)):
        if text[i] == "(":
            depth += 1
        elif text[i] == ")":
            depth -= 1
            if depth == 0:
                return text[idx : i + 1]
    raise SystemExit(f"unterminated symbol {name}")


def imu_symbol() -> str:
    # Pin numbers match Package_LGA LGA-14 3.0x2.5 mm, counter-clockwise
    # from pin 1, which matches DS-000347 Table 10 for the ICM-42688-P.
    pins = [
        (1, "SDO", "output", -17.78, 12.7, 0),
        (2, "RESV2", "passive", -17.78, 10.16, 0),
        (3, "RESV3", "passive", -17.78, 7.62, 0),
        (4, "INT1", "output", -17.78, 5.08, 0),
        (12, "CS", "input", -17.78, 0.0, 0),
        (13, "SCLK", "input", -17.78, -2.54, 0),
        (14, "SDI", "input", -17.78, -5.08, 0),
        (5, "VDDIO", "power_in", 0.0, 15.24, 270),
        (8, "VDD", "power_in", 5.08, 15.24, 270),
        (6, "GND", "power_in", 0.0, -15.24, 90),
        (7, "RESV7", "passive", 17.78, 10.16, 180),
        (9, "INT2", "passive", 17.78, 7.62, 180),
        (10, "RESV10", "passive", 17.78, 2.54, 180),
        (11, "RESV11", "passive", 17.78, 0.0, 180),
    ]
    body = []
    for num, name, etype, x, y, ang in pins:
        body.append(
            f"""\t\t(pin {etype} line
\t\t\t(at {x} {y} {ang})
\t\t\t(length 2.54)
\t\t\t(name "{name}"
\t\t\t\t(effects (font (size 1.27 1.27)))
\t\t\t)
\t\t\t(number "{num}"
\t\t\t\t(effects (font (size 1.27 1.27)))
\t\t\t)
\t\t)"""
        )
    pins_txt = "\n".join(body)
    return f"""(symbol "ICM-42688-P"
\t\t(exclude_from_sim no)
\t\t(in_bom yes)
\t\t(on_board yes)
\t\t(property "Reference" "U" (at -12.7 16.51 0) (effects (font (size 1.27 1.27))))
\t\t(property "Value" "ICM-42688-P" (at 10.16 16.51 0) (effects (font (size 1.27 1.27))))
\t\t(property "Footprint" "Package_LGA:LGA-14_3x2.5mm_P0.5mm_LayoutBorder3x4y" (at 0 -17.78 0) (effects (font (size 1.27 1.27)) (hide yes)))
\t\t(property "Datasheet" "https://product.tdk.com/system/files/dam/doc/product/sensor/mortion-inertial/imu/data_sheet/ds-000347-icm-42688-p-v1.6.pdf" (at 0 0 0) (effects (font (size 1.27 1.27)) (hide yes)))
\t\t(property "Description" "6-axis IMU, LGA-14 2.5x3 mm, SPI" (at 0 0 0) (effects (font (size 1.27 1.27)) (hide yes)))
\t\t(symbol "ICM-42688-P_0_1"
\t\t\t(rectangle (start -15.24 12.7) (end 15.24 -12.7)
\t\t\t\t(stroke (width 0.254) (type default))
\t\t\t\t(fill (type background))
\t\t\t)
\t\t)
\t\t(symbol "ICM-42688-P_1_1"
{pins_txt}
\t\t)
\t\t(embedded_fonts no)
\t)"""


class Sheet:
    def __init__(self) -> None:
        self.symbols_lib: list[str] = []
        self.instances: list[str] = []
        self.wires: list[str] = []
        self.labels: list[str] = []
        self.noconnects: list[str] = []
        self.texts: list[str] = []
        self.pin_index: dict[str, dict[str, tuple]] = {}
        self.alias: dict[str, str] = {}

    def add_lib_text(self, text: str, key: str) -> None:
        self.symbols_lib.append(text)
        self.pin_index[key] = parse_pins(text)

    def text(self, s: str, x: float, y: float, size: float = 2.0) -> None:
        self.texts.append(
            f'(text "{s}" (at {x} {y} 0) (effects (font (size {size} {size}))) (uuid "{uid()}"))'
        )

    def place(self, lib_id: str, ref: str, value: str, footprint: str, x: float, y: float) -> None:
        x = round(x / 2.54) * 2.54
        y = round(y / 2.54) * 2.54
        lib_id = self.alias.get(lib_id, lib_id)
        pins = self.pin_index[lib_id]
        pin_entries = "\n".join(f'\t\t(pin "{num}" (uuid "{uid()}"))' for num in pins)
        self.instances.append(
            f"""\t(symbol
\t\t(lib_id "{lib_id}")
\t\t(at {x} {y} 0)
\t\t(unit 1)
\t\t(exclude_from_sim no)
\t\t(in_bom yes)
\t\t(on_board yes)
\t\t(dnp no)
\t\t(uuid "{uid()}")
\t\t(property "Reference" "{ref}" (at {x} {y + 5} 0) (effects (font (size 1.27 1.27))))
\t\t(property "Value" "{value}" (at {x} {y - 5} 0) (effects (font (size 1.27 1.27))))
\t\t(property "Footprint" "{footprint}" (at {x} {y} 0) (effects (font (size 1.27 1.27)) (hide yes)))
\t\t(property "Datasheet" "~" (at {x} {y} 0) (effects (font (size 1.27 1.27)) (hide yes)))
{pin_entries}
\t\t(instances
\t\t\t(project "{PROJECT}"
\t\t\t\t(path "/{uid()}"
\t\t\t\t\t(reference "{ref}")
\t\t\t\t\t(unit 1)
\t\t\t\t)
\t\t\t)
\t\t)
\t)"""
        )
        # Stash placement for connections. Re-read from a side table.
        if not hasattr(self, "placed"):
            self.placed = {}
        self.placed[ref] = (lib_id, x, y, set())

    def _pin(self, ref: str, which: str):
        lib_id, x, y, used = self.placed[ref]
        pins = self.pin_index[lib_id]
        if which in pins:
            pin = pins[which]
        else:
            matches = [p for p in pins.values() if p[0] == which]
            if len(matches) != 1:
                raise SystemExit(f"{ref} pin {which} not unique ({len(matches)})")
            pin = matches[0]
        num = [n for n, p in pins.items() if p is pin][0]
        used.add(num)
        name, px, py, ang, hidden = pin
        # Symbol coordinates are Y-down relative to the sheet's Y-up origin.
        return num, (x + px, y - py), ang, hidden

    def connect(self, ref: str, which: str, net: str) -> None:
        _num, (wx, wy), ang, _hidden = self._pin(ref, which)
        rad = math.radians(ang)
        # Pin angle is in symbol space. Flip Y when stepping away from the body.
        ox = -math.cos(rad)
        oy = math.sin(rad)
        # Snap the stub to the 1.27 mm grid KiCad labels expect.
        ex = round((wx + ox * 2.54) * 1000) / 1000
        ey = round((wy + oy * 2.54) * 1000) / 1000
        wx = round(wx * 1000) / 1000
        wy = round(wy * 1000) / 1000
        self.wires.append(
            f'(wire (pts (xy {wx} {wy}) (xy {ex} {ey})) (stroke (width 0) (type default)) (uuid "{uid()}"))'
        )
        # Label angle points along the stub, away from the pin.
        lang = int(round((ang + 180) % 360))
        justify = "left" if lang in (0, 90) else "right"
        self.labels.append(
            f"""(global_label "{net}"
  (shape bidirectional)
  (at {ex} {ey} {lang})
  (effects (font (size 1.27 1.27)) (justify {justify}))
  (uuid "{uid()}")
  (property "Intersheetrefs" "${{INTERSHEET_REFS}}"
    (at {ex} {ey} 0)
    (effects (font (size 1.27 1.27)) (hide yes))
  )
)"""
        )

    def nc_rest(self, ref: str) -> None:
        lib_id, x, y, used = self.placed[ref]
        for num, (_name, px, py, _ang, hidden) in self.pin_index[lib_id].items():
            if num in used or hidden:
                continue
            wx = round((x + px) * 1000) / 1000
            wy = round((y - py) * 1000) / 1000
            self.noconnects.append(f'(no_connect (at {wx} {wy}) (uuid "{uid()}"))')
            used.add(num)

    def dump(self) -> str:
        libs = "\n".join(self.symbols_lib)
        body = "\n".join(self.instances + self.wires + self.labels + self.noconnects + self.texts)
        return f"""(kicad_sch
  (version 20250114)
  (generator "fc_build_hardware")
  (generator_version "9.0")
  (uuid "{uid()}")
  (paper "A1")
  (title_block
    (title "ESP32-S3 flight controller")
    (date "2026-12-08")
    (rev "A")
    (comment 1 "New design. Not a reconstruction of an existing board.")
  )
  (lib_symbols
{libs}
  )
{body}
  (sheet_instances
    (path "/" (page "1"))
  )
)
"""


def parse_pins(symbol_text: str) -> dict:
    """Map pin number -> (name, x, y, angle, hidden) for unit 1."""
    pins = {}
    # Walk pin blocks. Hidden is only the pin flag, not a font hide.
    idx = 0
    while True:
        i = symbol_text.find("(pin ", idx)
        if i < 0:
            break
        # Match this pin's parentheses.
        depth = 0
        end = i
        for j in range(i, len(symbol_text)):
            if symbol_text[j] == "(":
                depth += 1
            elif symbol_text[j] == ")":
                depth -= 1
                if depth == 0:
                    end = j + 1
                    break
        block = symbol_text[i:end]
        head = block.split("(name", 1)[0]
        hidden = "(hide yes)" in head
        name = _field(block, "name")
        number = _field(block, "number")
        at = _at(block)
        if name is None or number is None or at is None:
            idx = end
            continue
        pins[number] = (name, at[0], at[1], at[2], hidden)
        idx = end
    return pins


def _field(block: str, key: str):
    token = f'({key} "'
    i = block.find(token)
    if i < 0:
        return None
    j = block.find('"', i + len(token))
    return block[i + len(token) : j]


def _at(block: str):
    token = "(at "
    i = block.find(token)
    if i < 0:
        return None
    j = block.find(")", i)
    parts = block[i + 4 : j].split()
    if len(parts) < 2:
        return None
    ang = float(parts[2]) if len(parts) > 2 else 0.0
    return float(parts[0]), float(parts[1]), ang


def load_embedded(sheet: Sheet, filename: str, lib: str, name: str) -> None:
    text = (LIB / filename).read_text(errors="replace")
    raw = extract_symbol(text, name)
    # Rename only the root symbol. Unit names must stay unqualified or KiCad 9
    # refuses to load the sheet.
    raw = raw.replace(f'(symbol "{name}"', f'(symbol "{lib}:{name}"', 1)
    full = f"{lib}:{name}"
    sheet.add_lib_text(raw, full)
    sheet.alias[name] = full


def main() -> None:
    OUT.mkdir(parents=True, exist_ok=True)
    sheet = Sheet()
    imu = imu_symbol().replace('(symbol "ICM-42688-P"', '(symbol "fc:ICM-42688-P"', 1)
    sheet.add_lib_text(imu, "fc:ICM-42688-P")
    sheet.alias["ICM-42688-P"] = "fc:ICM-42688-P"
    parents = [
        ("Device.kicad_sym", "Device", "R"),
        ("Device.kicad_sym", "Device", "C"),
        ("Device.kicad_sym", "Device", "L"),
        ("Device.kicad_sym", "Device", "LED"),
        ("Diode.kicad_sym", "Diode", "SB120"),
        ("Switch.kicad_sym", "Switch", "SW_Push"),
        ("Connector_Generic.kicad_sym", "Connector_Generic", "Conn_01x02"),
        ("Connector_Generic.kicad_sym", "Connector_Generic", "Conn_01x03"),
        ("Connector_Generic.kicad_sym", "Connector_Generic", "Conn_01x04"),
        ("Connector.kicad_sym", "Connector", "Conn_Coaxial"),
        ("Connector.kicad_sym", "Connector", "USB_C_Receptacle_USB2.0_16P"),
        ("RF_Module.kicad_sym", "RF_Module", "ESP32-S3-WROOM-1"),
        ("RF_GPS.kicad_sym", "RF_GPS", "NEO-M8N"),
        ("Regulator_Switching.kicad_sym", "Regulator_Switching", "TLV62568DBV"),
        ("power.kicad_sym", "power", "PWR_FLAG"),
        ("power.kicad_sym", "power", "GND"),
        ("power.kicad_sym", "power", "+3V3"),
    ]
    for filename, lib, name in parents:
        load_embedded(sheet, filename, lib, name)
    # Derived symbols store no pins of their own. Copy them from the parent.
    for text in sheet.symbols_lib:
        if "(extends " not in text:
            continue
        child = text.split('(symbol "', 1)[1].split('"', 1)[0]
        parent = text.split('(extends "', 1)[1].split('"', 1)[0]
        if child in sheet.pin_index and not sheet.pin_index[child] and parent in sheet.pin_index:
            sheet.pin_index[child] = sheet.pin_index[parent]

    R = "Resistor_SMD:R_0603_1608Metric"
    C0603 = "Capacitor_SMD:C_0603_1608Metric"
    C0805 = "Capacitor_SMD:C_0805_2012Metric"
    L0805 = "Inductor_SMD:L_0805_2012Metric"
    LPOWER = "Inductor_SMD:L_Wuerth_MAPI-4020"
    HDR2 = "Connector_PinHeader_2.54mm:PinHeader_1x02_P2.54mm_Vertical"
    HDR3 = "Connector_PinHeader_2.54mm:PinHeader_1x03_P2.54mm_Vertical"
    HDR4 = "Connector_PinHeader_2.54mm:PinHeader_1x04_P2.54mm_Vertical"
    JST = "Connector_JST:JST_PH_B2B-PH-K_1x02_P2.00mm_Vertical"
    SW = "Button_Switch_THT:SW_PUSH_6mm"
    LED = "LED_SMD:LED_0603_1608Metric"
    USB = "Connector_USB:USB_C_Receptacle_HRO_TYPE-C-31-M-12"
    UFL = "Connector_Coaxial:U.FL_Hirose_U.FL-R-SMT-1_Vertical"

    sheet.text("NEW DESIGN  -  not a reconstruction", 20, 560, 3.5)
    sheet.text("Power: 2S LiPo or USB 5V, diode-OR into a TLV62569 3.3V buck", 20, 552, 1.8)
    sheet.text("ESP32-S3-WROOM-1, ICM-42688-P SPI, NEO-M8N UART", 20, 546, 1.8)

    # Battery and USB into the buck.
    sheet.place("Conn_01x02", "J1", "VBAT", JST, 40, 500)
    sheet.connect("J1", "1", "VBAT")
    sheet.connect("J1", "2", "GND")

    sheet.place("SB120", "D1", "SS14", "Diode_SMD:D_SMA", 80, 500)
    sheet.place("SB120", "D2", "SS14", "Diode_SMD:D_SMA", 80, 470)
    # Pin names confirmed at runtime below if this throws.
    sheet.connect("D1", "A", "VBAT")
    sheet.connect("D1", "K", "VIN_BUCK")
    sheet.connect("D2", "A", "VBUS")
    sheet.connect("D2", "K", "VIN_BUCK")

    sheet.place("USB_C_Receptacle_USB2.0_16P", "J2", "USB-C", USB, 40, 420)
    sheet.connect("J2", "A4", "VBUS")
    sheet.connect("J2", "A1", "GND")
    sheet.connect("J2", "S1", "GND")
    sheet.connect("J2", "A5", "USB_CC1")
    sheet.connect("J2", "B5", "USB_CC2")
    sheet.connect("J2", "A6", "USB_DP")
    sheet.connect("J2", "B6", "USB_DP")
    sheet.connect("J2", "A7", "USB_DM")
    sheet.connect("J2", "B7", "USB_DM")
    sheet.nc_rest("J2")

    sheet.place("R", "R1", "5.1k", R, 110, 430)
    sheet.place("R", "R2", "5.1k", R, 110, 410)
    sheet.connect("R1", "1", "USB_CC1")
    sheet.connect("R1", "2", "GND")
    sheet.connect("R2", "1", "USB_CC2")
    sheet.connect("R2", "2", "GND")

    sheet.place("R", "R3", "22", R, 140, 450)
    sheet.place("R", "R4", "22", R, 140, 435)
    sheet.connect("R3", "1", "USB_DP")
    sheet.connect("R3", "2", "USB_DP_MCU")
    sheet.connect("R4", "1", "USB_DM")
    sheet.connect("R4", "2", "USB_DM_MCU")

    sheet.place("C", "C1", "10uF", C0805, 130, 500)
    sheet.connect("C1", "1", "VIN_BUCK")
    sheet.connect("C1", "2", "GND")

    sheet.place("TLV62568DBV", "U4", "TLV62569DBV", "Package_TO_SOT_SMD:SOT-23-5", 180, 490)
    sheet.connect("U4", "VIN", "VIN_BUCK")
    sheet.connect("U4", "EN", "VIN_BUCK")
    sheet.connect("U4", "GND", "GND")
    sheet.connect("U4", "SW", "SW")
    sheet.connect("U4", "FB", "FB")

    sheet.place("L", "L1", "2.2uH", LPOWER, 220, 500)
    sheet.connect("L1", "1", "SW")
    sheet.connect("L1", "2", "+3V3")
    sheet.place("C", "C2", "22uF", C0805, 250, 500)
    sheet.connect("C2", "1", "+3V3")
    sheet.connect("C2", "2", "GND")
    sheet.place("R", "R5", "453k", R, 220, 470)
    sheet.place("R", "R6", "100k", R, 250, 470)
    sheet.connect("R5", "1", "+3V3")
    sheet.connect("R5", "2", "FB")
    sheet.connect("R6", "1", "FB")
    sheet.connect("R6", "2", "GND")

    # Power flags so ERC sees the 3.3V and GND nets driven.
    sheet.place("PWR_FLAG", "PWR1", "PWR_FLAG", "", 280, 510)
    sheet.connect("PWR1", "1", "+3V3")
    sheet.place("PWR_FLAG", "PWR2", "PWR_FLAG", "", 280, 490)
    sheet.connect("PWR2", "1", "GND")
    sheet.place("PWR_FLAG", "PWR3", "PWR_FLAG", "", 280, 470)
    sheet.connect("PWR3", "1", "VIN_BUCK")
    sheet.place("GND", "GND1", "GND", "", 300, 490)
    sheet.connect("GND1", "1", "GND")
    sheet.place("+3V3", "+3V1", "+3V3", "", 300, 510)
    sheet.connect("+3V1", "1", "+3V3")

    # MCU.
    sheet.place(
        "ESP32-S3-WROOM-1",
        "U1",
        "ESP32-S3-WROOM-1",
        "RF_Module:ESP32-S3-WROOM-1",
        180,
        300,
    )
    sheet.connect("U1", "3V3", "+3V3")
    sheet.connect("U1", "1", "GND")
    sheet.connect("U1", "EN", "EN")
    sheet.connect("U1", "IO0", "IO0")
    sheet.connect("U1", "IO4", "M1")
    sheet.connect("U1", "IO5", "M2")
    sheet.connect("U1", "IO6", "M3")
    sheet.connect("U1", "IO7", "M4")
    sheet.connect("U1", "IO8", "LED")
    sheet.connect("U1", "IO9", "IMU_INT")
    sheet.connect("U1", "IO10", "IMU_CS")
    sheet.connect("U1", "IO11", "IMU_MOSI")
    sheet.connect("U1", "IO12", "IMU_SCK")
    sheet.connect("U1", "IO13", "IMU_MISO")
    sheet.connect("U1", "IO14", "GPS_TP")
    sheet.connect("U1", "IO17", "GPS_RX")
    sheet.connect("U1", "IO18", "GPS_TX")
    sheet.connect("U1", "USB_D-", "USB_DM_MCU")
    sheet.connect("U1", "USB_D+", "USB_DP_MCU")
    sheet.connect("U1", "TXD0", "DBG_TX")
    sheet.connect("U1", "RXD0", "DBG_RX")
    sheet.nc_rest("U1")

    sheet.place("R", "R7", "10k", R, 120, 340)
    sheet.place("C", "C3", "1uF", C0603, 120, 320)
    sheet.place("SW_Push", "SW1", "RESET", SW, 90, 330)
    sheet.connect("R7", "1", "+3V3")
    sheet.connect("R7", "2", "EN")
    sheet.connect("C3", "1", "EN")
    sheet.connect("C3", "2", "GND")
    sheet.connect("SW1", "1", "EN")
    sheet.connect("SW1", "2", "GND")

    sheet.place("R", "R8", "10k", R, 120, 280)
    sheet.place("SW_Push", "SW2", "BOOT", SW, 90, 270)
    sheet.connect("R8", "1", "+3V3")
    sheet.connect("R8", "2", "IO0")
    sheet.connect("SW2", "1", "IO0")
    sheet.connect("SW2", "2", "GND")

    sheet.place("C", "C4", "10uF", C0805, 250, 360)
    sheet.place("C", "C5", "100nF", C0603, 270, 360)
    sheet.connect("C4", "1", "+3V3")
    sheet.connect("C4", "2", "GND")
    sheet.connect("C5", "1", "+3V3")
    sheet.connect("C5", "2", "GND")

    sheet.place("R", "R9", "1k", R, 250, 250)
    sheet.place("LED", "D3", "GREEN", LED, 280, 250)
    sheet.connect("R9", "1", "LED")
    sheet.connect("R9", "2", "LED_A")
    sheet.connect("D3", "A", "LED_A")
    sheet.connect("D3", "K", "GND")

    # IMU.
    sheet.place("ICM-42688-P", "U2", "ICM-42688-P", "Package_LGA:LGA-14_3x2.5mm_P0.5mm_LayoutBorder3x4y", 400, 340)
    for resv in ("RESV2", "RESV3", "RESV7", "RESV10", "RESV11", "INT2", "GND"):
        sheet.connect("U2", resv, "GND")
    sheet.connect("U2", "VDD", "+3V3")
    sheet.connect("U2", "VDDIO", "+3V3")
    sheet.connect("U2", "SDO", "IMU_MISO")
    sheet.connect("U2", "SDI", "IMU_MOSI")
    sheet.connect("U2", "SCLK", "IMU_SCK")
    sheet.connect("U2", "CS", "IMU_CS")
    sheet.connect("U2", "INT1", "IMU_INT")
    sheet.place("C", "C6", "100nF", C0603, 450, 360)
    sheet.place("C", "C7", "10uF", C0805, 470, 360)
    sheet.connect("C6", "1", "+3V3")
    sheet.connect("C6", "2", "GND")
    sheet.connect("C7", "1", "+3V3")
    sheet.connect("C7", "2", "GND")
    sheet.place("R", "R10", "10k", R, 450, 310)
    sheet.connect("R10", "1", "+3V3")
    sheet.connect("R10", "2", "IMU_CS")

    # GPS.
    sheet.place("NEO-M8N", "U3", "NEO-M8N", "RF_GPS:ublox_NEO", 560, 320)
    sheet.connect("U3", "VCC", "+3V3")
    sheet.connect("U3", "V_BCKP", "+3V3")
    sheet.connect("U3", "VDD_USB", "+3V3")
    sheet.connect("U3", "10", "GND")
    sheet.connect("U3", "TXD/SPI_MISO", "GPS_TX")
    sheet.connect("U3", "RXD/SPI_MOSI", "GPS_RX")
    sheet.connect("U3", "TIMEPULSE", "GPS_TP")
    sheet.connect("U3", "D_SEL", "GPS_DSEL")
    sheet.connect("U3", "~{RESET}", "GPS_RST")
    sheet.connect("U3", "~{SAFEBOOT}", "GPS_SAFE")
    sheet.connect("U3", "RF_IN", "GPS_RF")
    sheet.connect("U3", "VCC_RF", "VCC_RF")
    sheet.nc_rest("U3")

    sheet.place("R", "R11", "10k", R, 640, 400)
    sheet.place("R", "R12", "10k", R, 660, 400)
    sheet.place("R", "R13", "10k", R, 680, 400)
    sheet.connect("R11", "1", "+3V3")
    sheet.connect("R11", "2", "GPS_DSEL")
    sheet.connect("R12", "1", "+3V3")
    sheet.connect("R12", "2", "GPS_RST")
    sheet.connect("R13", "1", "+3V3")
    sheet.connect("R13", "2", "GPS_SAFE")
    sheet.place("C", "C8", "100nF", C0603, 640, 280)
    sheet.place("C", "C9", "10uF", C0805, 660, 280)
    sheet.connect("C8", "1", "+3V3")
    sheet.connect("C8", "2", "GND")
    sheet.connect("C9", "1", "+3V3")
    sheet.connect("C9", "2", "GND")
    sheet.place("C", "C10", "10nF", C0603, 700, 340)
    sheet.connect("C10", "1", "VCC_RF")
    sheet.connect("C10", "2", "GND")
    sheet.place("L", "L2", "27nH", L0805, 700, 310)
    sheet.connect("L2", "1", "VCC_RF")
    sheet.connect("L2", "2", "GPS_RF")
    sheet.place("Conn_Coaxial", "J3", "U.FL", UFL, 740, 310)
    sheet.connect("J3", "1", "GPS_RF")
    sheet.connect("J3", "2", "GND")

    # Motor and debug headers. Signal, no 5V BEC on this board.
    motors = [("J4", "M1", 40), ("J5", "M2", 20), ("J6", "M3", 0), ("J7", "M4", -20)]
    for ref, net, dy in motors:
        sheet.place("Conn_01x03", ref, net, HDR3, 400, 160 + dy)
        sheet.connect(ref, "1", "GND")
        sheet.connect(ref, "2", "+3V3")
        sheet.connect(ref, "3", net)
    sheet.place("Conn_01x04", "J8", "DEBUG", HDR4, 480, 160)
    sheet.connect("J8", "1", "GND")
    sheet.connect("J8", "2", "+3V3")
    sheet.connect("J8", "3", "DBG_TX")
    sheet.connect("J8", "4", "DBG_RX")

    # Silence unused import if a header footprint constant is informational.
    _ = HDR2

    sch = OUT / "flight-controller.kicad_sch"
    sch.write_text(sheet.dump())
    pro = OUT / "flight-controller.kicad_pro"
    pro.write_text(
        """{
  "board": {"design_settings": {"defaults": {}, "diff_pair_dimensions": [], "drc_exclusions": [], "rules": {}, "track_widths": [], "via_dimensions": []}},
  "boards": [],
  "libraries": {"pinned_footprint_libs": [], "pinned_symbol_libs": []},
  "meta": {"filename": "flight-controller.kicad_pro", "version": 1},
  "net_settings": {"classes": [], "meta": {"version": 0}},
  "pcbnew": {"page_layout_descr_file": ""},
  "sheets": [],
  "text_variables": {}
}
"""
    )
    print(f"wrote {sch}")


if __name__ == "__main__":
    main()
