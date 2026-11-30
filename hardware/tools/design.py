"""JointModule v1.1 - single source of truth (parts, pins, nets, placement).

Compact CAN smart-stepper for the back of a NEMA17 (42 x 42 mm, 4 layers).
Board coordinates: mm, origin = top-left corner, y down. Top (F) faces away from the motor,
bottom (B) faces the motor; the AS5048A sits on B, centred on the shaft (21, 21).

v1.1 changes against v1.0 (see REVIEW.md for the reasoning):
  1. ESP32-C3 SuperMini footprint corrected to the real module: with the module component-side up and
     USB-C toward the board edge, 5V/GND/3V3/IO4..IO0 are on the RIGHT row, IO5..IO10/IO20/IO21 on the LEFT.
     v1.0 had them mirrored (5V would have landed on an IO pin).
  2. CAN RX moved off strapping pin IO2 (a dominant bus during reset could stop the board booting).
     IO2 now carries AS5048A CSn, which has a 10k pull-up, so IO2 is always HIGH at reset.
  3. TVS SMAJ26A -> SMAJ24A: breakdown 26.7 V min instead of 28.9 V, closer to the TMC2209 29 V limit.
  4. Added C22 100 nF HF bypass on the buck VIN pin; added C23 100 nF on the SuperMini 5V pin.
  6. XT30 polarity: + on pad 2 (footprint's chamfer/+ mark), - on pad 1. v1.0 had it reversed.
  5. TMC2209 pins 7 (SPREAD) / 20 (STDBY) / 25 (NC) labelled per datasheet rev 1.08.
"""

PROJECT = "JointModule"
BOARD_W = 42.0
BOARD_H = 42.0
CORNER_R = 3.0
REV = "1.1"
TITLE = "CAN smart-stepper joint module (NEMA17, 42x42)"
COMMENT = "ESP32-C3 SuperMini + TMC2209 + AS5048A + SN65HVD230, 12-24V, 4-layer"
OFFSET = (100.0, 60.0)          # where the board sits on the KiCad page

SYMBOLS = {
    "ESP32C3_SuperMini": dict(prefix="A", desc="ESP32-C3 SuperMini module (2x8 2.54 mm headers)", pins=[
        ("1", "5V", "L", "power_in"), ("2", "GND", "L", "power_in"), ("3", "3V3", "L", "power_out"),
        ("4", "IO4/ADC1", "L", "bidirectional"), ("5", "IO3", "L", "bidirectional"),
        ("6", "IO2/STRAP", "L", "bidirectional"), ("7", "IO1", "L", "bidirectional"),
        ("8", "IO0", "L", "bidirectional"),
        ("9", "IO5", "R", "bidirectional"), ("10", "IO6", "R", "bidirectional"),
        ("11", "IO7", "R", "bidirectional"), ("12", "IO8/LED/STRAP", "R", "bidirectional"),
        ("13", "IO9/BOOT", "R", "bidirectional"), ("14", "IO10", "R", "bidirectional"),
        ("15", "IO20/RX", "R", "bidirectional"), ("16", "IO21/TX", "R", "bidirectional"),
    ]),
    "TMC2209": dict(prefix="U", desc="TMC2209-LA stepper driver, QFN28 5x5 + EP", pins=[
        ("2", "~{ENN}", "L", "input"), ("16", "STEP", "L", "input"), ("19", "DIR", "L", "input"),
        ("14", "PDN_UART", "L", "bidirectional"), ("9", "MS1_AD0", "L", "input"),
        ("10", "MS2_AD1", "L", "input"), ("7", "SPREAD", "L", "input"), ("13", "CLK", "L", "input"),
        ("20", "STDBY", "L", "input"), ("17", "VREF", "L", "input"), ("11", "DIAG", "L", "output"),
        ("12", "INDEX", "L", "output"), ("15", "VCC_IO", "L", "power_in"), ("8", "5VOUT", "L", "power_out"),
        ("22", "VS", "R", "power_in"), ("28", "VS", "R", "power_in"), ("6", "VCP", "R", "passive"),
        ("4", "CPO", "R", "passive"), ("5", "CPI", "R", "passive"), ("24", "OA1", "R", "output"),
        ("21", "OA2", "R", "output"), ("26", "OB1", "R", "output"), ("1", "OB2", "R", "output"),
        ("23", "BRA", "R", "passive"), ("27", "BRB", "R", "passive"), ("3", "GND", "R", "power_in"),
        ("18", "GND", "R", "power_in"), ("25", "NC", "R", "passive"), ("29", "EP/GND", "R", "power_in"),
    ]),
    "SN65HVD230": dict(prefix="U", desc="3.3V CAN transceiver, SOIC-8", pins=[
        ("1", "D", "L", "input"), ("4", "R", "L", "output"), ("8", "Rs", "L", "input"),
        ("5", "Vref", "L", "output"),
        ("3", "VCC", "R", "power_in"), ("7", "CANH", "R", "bidirectional"),
        ("6", "CANL", "R", "bidirectional"), ("2", "GND", "R", "power_in"),
    ]),
    "AS5048A": dict(prefix="U", desc="AS5048A 14-bit magnetic encoder, SPI, TSSOP14", pins=[
        ("1", "CSn", "L", "input"), ("2", "CLK", "L", "input"),
        ("3", "MISO", "L", "tri_state"), ("4", "MOSI", "L", "input"),
        ("5", "TEST(GND)", "L", "passive"), ("6", "TEST", "L", "passive"), ("7", "TEST", "L", "passive"),
        ("14", "PWM", "R", "output"), ("13", "GND", "R", "power_in"),
        ("12", "VDD3V", "R", "power_in"), ("11", "VDD5V", "R", "power_in"),
        ("10", "TEST", "R", "passive"), ("9", "TEST", "R", "passive"), ("8", "TEST", "R", "passive"),
    ]),
    "LMR51430": dict(prefix="U", desc="TI 4.5-36V 3A synchronous buck, 1.1 MHz (Y), SOT-23-6", pins=[
        ("3", "VIN", "L", "power_in"), ("5", "EN", "L", "input"), ("1", "GND", "L", "power_in"),
        ("2", "SW", "R", "output"), ("6", "CB", "R", "passive"), ("4", "FB", "R", "input"),
    ]),
    "PMOS_SOT23": dict(prefix="Q", desc="P-channel MOSFET, SOT-23 (1=G 2=S 3=D)", pins=[
        ("3", "D", "L", "passive"), ("2", "S", "R", "passive"), ("1", "G", "R", "input"),
    ]),
    "ESD_CAN": dict(prefix="D", desc="CAN ESD protection, SOT-23 (1,2 lines, 3 GND)", pins=[
        ("1", "IO1", "L", "passive"), ("2", "IO2", "L", "passive"), ("3", "GND", "R", "passive"),
    ]),
    "R": dict(prefix="R", desc="Resistor", two=("~", "~")),
    "C": dict(prefix="C", desc="Capacitor", two=("~", "~")),
    "CP": dict(prefix="C", desc="Polarised capacitor (pin 1 = +)", two=("+", "-")),
    "L": dict(prefix="L", desc="Inductor", two=("~", "~")),
    "D_Schottky": dict(prefix="D", desc="Schottky diode (pin 1 = K)", two=("K", "A")),
    "D_Zener": dict(prefix="D", desc="Zener diode (pin 1 = K)", two=("K", "A")),
    "D_TVS": dict(prefix="D", desc="Unidirectional TVS (pin 1 = K)", two=("K", "A")),
    "Fuse": dict(prefix="F", desc="Fuse", two=("~", "~")),
    "SolderJumper_Open": dict(prefix="JP", desc="Solder jumper, open by default", two=("A", "B")),
    "Conn_01x02": dict(prefix="J", desc="2-pin connector", pins=[("1", "Pin_1", "L", "passive"),
                                                                ("2", "Pin_2", "L", "passive")]),
    "Conn_01x04": dict(prefix="J", desc="4-pin connector", pins=[(str(i), f"Pin_{i}", "L", "passive")
                                                                for i in range(1, 5)]),
    "Conn_01x04_MP": dict(prefix="J", desc="4-pin connector with mounting pads (MP tied to GND)",
                          pins=[(str(i), f"Pin_{i}", "L", "passive") for i in range(1, 5)] + [("MP", "MP", "R", "passive")]),
    "MountingHole": dict(prefix="H", desc="M3 mounting hole", pins=[]),
}

FP = {
    "R0603": "Resistor_SMD:R_0603_1608Metric",
    "R1206": "Resistor_SMD:R_1206_3216Metric",
    "C0603": "Capacitor_SMD:C_0603_1608Metric",
    "C0805": "Capacitor_SMD:C_0805_2012Metric",
    "C1206": "Capacitor_SMD:C_1206_3216Metric",
    "CP63": "Capacitor_SMD:CP_Elec_6.3x7.7",
    "SMA": "Diode_SMD:D_SMA",
    "SOD123": "Diode_SMD:D_SOD-123",
    "SOT23": "Package_TO_SOT_SMD:SOT-23",
    "TSOT6": "Package_TO_SOT_SMD:TSOT-23-6",
    "SOIC8": "Package_SO:SOIC-8_3.9x4.9mm_P1.27mm",
    "TSSOP14": "Package_SO:TSSOP-14_4.4x5mm_P0.65mm",
    "QFN28": "JointModule:TMC2209_QFN-28-1EP_5x5mm_P0.5mm_EP3.6mm_ThermalVias_0.3mm",  # DFM: 16x 0.3 mm vias, 3.6 mm EP
    "L4030": "Inductor_SMD:L_Changjiang_FNR4030S",
    "F1206": "Fuse:Fuse_1206_3216Metric",
    "XT30": "Connector_AMASS:AMASS_XT30U-M_1x02_P5.0mm_Vertical",
    "XH4": "Connector_JST:JST_XH_B4B-XH-A_1x04_P2.50mm_Vertical",
    "GH4": "Connector_JST:JST_GH_SM04B-GHS-TB_1x04-1MP_P1.25mm_Horizontal",
    "SJ": "Jumper:SolderJumper-2_P1.3mm_Open_RoundedPad1.0x1.5mm",
    "M3": "MountingHole:MountingHole_3.2mm_M3",
    "SUPERMINI": "JointModule:ESP32C3_SuperMini_2x8_P2.54_W15.24",
}

PARTS = []


def part(ref, sym, value, fp, pins, pos, mpn="", side="F", block="misc", lcsc=""):
    PARTS.append(dict(ref=ref, sym=sym, value=value, fp=FP[fp], pins=pins,
                      pos=pos, mpn=mpn, side=side, block=block, lcsc=lcsc))


# ---------------- power input + protection --------------------------------
# XT30: the KiCad/Amass footprint marks pad 2 as "+" (chamfered corner of the housing) and pad 1 as "-".
part("J1", "Conn_01x02", "XT30 12-24V", "XT30", {"1": "GND", "2": "VIN_RAW"}, (4.5, 13.5, 270),
     "Amass XT30U-M (male, vertical PCB)", block="power", lcsc="C99101")
part("F1", "Fuse", "3A", "F1206", {"1": "VIN_RAW", "2": "VIN_F"}, (9.4, 18.6, 90),
     "Littelfuse 0437003.WR (3A fast, 32V, 1206)", block="power")
part("Q1", "PMOS_SOT23", "SI2319CDS", "SOT23", {"1": "Q1_G", "2": "VIN_P", "3": "VIN_F"}, (10.4, 12.8, 0),
     "Vishay SI2319CDS-T1-GE3 (-40V 4.4A P-MOSFET) reverse polarity", block="power")
part("D2", "D_Zener", "BZT52C12", "SOD123", {"1": "VIN_P", "2": "Q1_G"}, (13.6, 13.0, 90),
     "BZT52C12 (12V zener, Q1 gate clamp)", block="power")
part("R1", "R", "100k", "R0603", {"1": "Q1_G", "2": "GND"}, (12.3, 16.9, 90), "0603 100k 1%", block="power")
part("Q3", "PMOS_SOT23", "SI2319CDS", "SOT23", {"1": "Q3_G", "2": "VIN_P", "3": "+24V"}, (11.0, 11.5, 0),
     "Vishay SI2319CDS-T1-GE3 inrush soft-start", side="B", block="power")
part("D6", "D_Zener", "BZT52C12", "SOD123", {"1": "VIN_P", "2": "Q3_G"}, (11.0, 15.0, 0),
     "BZT52C12 (12V zener, Q3 gate clamp)", side="B", block="power")
part("C20", "C", "4.7uF 25V", "C0805", {"1": "VIN_P", "2": "Q3_G"}, (8.6, 18.5, 90),
     "0805 4.7uF 25V X5R (holds Q3 off at plug-in)", side="B", block="power")
part("R17", "R", "100k", "R0603", {"1": "Q3_G", "2": "GND"}, (10.6, 18.5, 90), "0603 100k 1%", side="B", block="power")
part("C21", "C", "470nF 50V", "C0603", {"1": "+24V", "2": "SS_N"}, (12.2, 18.5, 90),
     "0603 470nF 50V X7R (soft-start ramp)", side="B", block="power")
part("R18", "R", "1k", "R0603", {"1": "SS_N", "2": "Q3_G"}, (13.8, 18.5, 90), "0603 1k", side="B", block="power")
part("D1", "D_TVS", "SMAJ24A", "SMA", {"1": "+24V", "2": "GND"}, (12.0, 25.0, 0),
     "SMAJ24A (24V standoff, 26.7V min breakdown)", side="B", block="power")
part("C1", "CP", "100uF 35V", "CP63", {"1": "+24V", "2": "GND"}, (30.5, 28.5, 90),
     "100uF 35V 105C low-ESR alu SMD 6.3x7.7 (e.g. Panasonic EEE-FK1V101P)", block="power")
part("C2", "C", "4.7uF 50V", "C1206", {"1": "+24V", "2": "GND"}, (15.5, 31.5, 90),
     "1206 4.7uF 50V X7R", block="power")
part("C3", "C", "100nF 50V", "C0603", {"1": "+24V", "2": "GND"}, (17.0, 30.0, 90),
     "0603 100nF 50V X7R (VS pin 22)", side="B", block="power")
part("C4", "C", "100nF 50V", "C0603", {"1": "+24V", "2": "GND"}, (25.0, 30.0, 90),
     "0603 100nF 50V X7R (VS pin 28)", side="B", block="power")

# ---------------- 24V -> 5V buck (LMR51430Y, 1.1 MHz synchronous) -----------
part("U2", "LMR51430", "LMR51430YDDCR", "TSOT6",
     {"1": "GND", "2": "SW", "3": "+24V", "4": "FB", "5": "EN_BUCK", "6": "BST"}, (6.5, 25.3, 180),
     "TI LMR51430YDDCR (36V 3A sync buck, 1.1MHz)", block="buck")
part("C22", "C", "100nF 50V", "C0603", {"1": "+24V", "2": "GND"}, (6.5, 22.5, 0),
     "0603 100nF 50V X7R (HF bypass at U2 VIN)", block="buck")
part("C5", "C", "4.7uF 50V", "C1206", {"1": "+24V", "2": "GND"}, (11.0, 24.0, 0), "1206 4.7uF 50V X7R", block="buck")
part("C8", "C", "100nF", "C0603", {"1": "BST", "2": "SW"}, (6.5, 28.0, 0), "0603 100nF 25V X7R (CB-SW)", block="buck")
part("L1", "L", "6.8uH", "L4030", {"1": "SW", "2": "+5V"}, (11.3, 28.4, 270),
     "6.8uH 4x4x3mm shielded, Isat>=1.5A (Changjiang FNR4030S6R8MT)", block="buck")
part("C6", "C", "22uF 10V", "C1206", {"1": "+5V", "2": "GND"}, (11.0, 32.6, 0), "1206 22uF 10V X5R", block="buck")
part("C10", "C", "22uF 10V", "C0805", {"1": "+5V", "2": "GND"}, (6.8, 30.0, 0), "0805 22uF 10V X5R", block="buck")
part("R5", "R", "100k", "R0603", {"1": "+5V", "2": "FB"}, (3.0, 24.6, 90), "0603 100k 1% (FB top)", side="B", block="buck")
part("C7", "C", "22pF", "C0603", {"1": "+5V", "2": "FB"}, (4.6, 24.6, 90), "0603 22pF C0G (feed-forward)", side="B", block="buck")
part("R6", "R", "13.7k", "R0603", {"1": "FB", "2": "GND"}, (3.0, 27.6, 90), "0603 13.7k 1% -> 4.98V", side="B", block="buck")
part("R7", "R", "100k", "R0603", {"1": "+24V", "2": "EN_BUCK"}, (8.6, 31.2, 0), "0603 100k 1% (UVLO top)", side="B", block="buck")
part("R8", "R", "15.8k", "R0603", {"1": "EN_BUCK", "2": "GND"}, (8.6, 32.8, 0),
     "0603 15.8k 1% (UVLO on ~9V)", side="B", block="buck")
part("D3", "D_Schottky", "B5819W", "SOD123", {"1": "5V_MCU", "2": "+5V"}, (12.0, 2.2, 180),
     "B5819W (USB 5V can't back-feed the buck)", block="buck")
part("C9", "C", "10uF", "C0805", {"1": "5V_MCU", "2": "GND"}, (12.5, 5.2, 0), "0805 10uF 16V X5R", block="buck")

# ---------------- MCU: ESP32-C3 SuperMini -------------------------------------
# A1 pin numbers follow the symbol; the footprint puts 1-8 on the RIGHT row (5V at top) and 9-16 on the LEFT.
part("A1", "ESP32C3_SuperMini", "ESP32-C3 SuperMini", "SUPERMINI",
     {"1": "5V_MCU", "2": "GND", "3": "+3V3", "4": "VSENSE", "5": "TMC_EN", "6": "ENC_CS",
      "7": "DIR", "8": "STEP", "9": "CAN_RX", "10": "ENC_SCK", "11": "ENC_MOSI", "12": "CAN_TX",
      "13": None, "14": "ENC_MISO", "15": "TMC_UART", "16": "UART_TX"}, (24.0, 11.6, 0),
     "ESP32-C3 SuperMini + 2x 1x08 2.54mm male headers", block="mcu")
part("C23", "C", "100nF", "C0603", {"1": "5V_MCU", "2": "GND"}, (34.4, 10.5, 90), "0603 100nF (5V pin bypass)", side="B", block="mcu")
part("C12", "C", "10uF", "C0805", {"1": "+3V3", "2": "GND"}, (19.2, 9.5, 90), "0805 10uF 16V X5R", block="mcu")
part("R9", "R", "10k", "R0603", {"1": "TMC_EN", "2": "+3V3"}, (19.2, 12.8, 90),
     "0603 10k (driver OFF during boot)", block="mcu")
part("R11", "R", "100k", "R0603", {"1": "+24V", "2": "VSENSE"}, (19.0, 16.4, 90), "0603 100k 1%", block="mcu")
part("R12", "R", "10k", "R0603", {"1": "VSENSE", "2": "GND"}, (20.7, 16.4, 90), "0603 10k 1%", block="mcu")
part("C11", "C", "100nF", "C0603", {"1": "VSENSE", "2": "GND"}, (22.4, 16.4, 90), "0603 100nF", block="mcu")
part("R10", "R", "1k", "R0603", {"1": "UART_TX", "2": "TMC_UART"}, (29.0, 19.2, 90),
     "0603 1k (single-wire UART)", block="mcu")

# ---------------- CAN ---------------------------------------------------------
part("U3", "SN65HVD230", "SN65HVD230", "SOIC8",
     {"1": "CAN_TX", "2": "GND", "3": "+3V3", "4": "CAN_RX", "5": None, "6": "CANL", "7": "CANH", "8": "GND"},
     (25.5, 6.2, 0), "TI SN65HVD230DR", block="can")
part("C13", "C", "100nF", "C0603", {"1": "+3V3", "2": "GND"}, (20.7, 6.2, 90), "0603 100nF", block="can")
part("D5", "ESD_CAN", "PESD1CAN", "SOT23", {"1": "CANH", "2": "CANL", "3": "GND"}, (27.5, 12.5, 0),
     "Nexperia PESD1CAN,215", block="can")
part("R13", "R", "120R", "R0603", {"1": "CANH", "2": "TERM"}, (37.0, 18.8, 90),
     "0603 120R (bus termination)", side="B", block="can")
part("JP1", "SolderJumper_Open", "TERM 120R", "SJ", {"1": "TERM", "2": "CANL"}, (39.4, 18.8, 90),
     "close ONLY on the last module of the bus", side="B", block="can")
part("J3", "Conn_01x04_MP", "CAN A", "GH4", {"1": "CANH", "2": "CANL", "3": "GND", "4": None, "MP": "GND"}, (38.6, 13.8, 90),
     "JST SM04B-GHS-TB (GH 1.25mm, right angle)", block="can")
part("J4", "Conn_01x04_MP", "CAN B", "GH4", {"1": "CANH", "2": "CANL", "3": "GND", "4": None, "MP": "GND"}, (38.6, 23.8, 90),
     "JST SM04B-GHS-TB (GH 1.25mm, right angle)", block="can")

# ---------------- encoder (motor side, centred on the shaft) ------------------
part("U4", "AS5048A", "AS5048A", "TSSOP14",
     {"1": "ENC_CS", "2": "ENC_SCK", "3": "ENC_MISO", "4": "ENC_MOSI", "5": "GND",
      "6": None, "7": None, "8": None, "9": None, "10": None,
      "11": "+3V3", "12": "+3V3", "13": "GND", "14": None},
     (21.0, 21.0, 90), "ams AS5048A-HTSP", side="B", block="enc")
part("C14", "C", "100nF", "C0603", {"1": "+3V3", "2": "GND"}, (24.6, 21.0, 90), "0603 100nF", side="B", block="enc")
part("C15", "C", "1uF", "C0603", {"1": "+3V3", "2": "GND"}, (26.1, 21.0, 90), "0603 1uF", side="B", block="enc")
part("R14", "R", "10k", "R0603", {"1": "ENC_CS", "2": "+3V3"}, (17.3, 24.0, 90),
     "0603 10k (CS idle high; also holds strap IO2 HIGH)", side="B", block="enc")

# ---------------- TMC2209 driver ---------------------------------------------
part("U1", "TMC2209", "TMC2209-LA", "QFN28",
     {"1": "OB2", "2": "TMC_EN", "3": "GND", "4": "CPO", "5": "CPI", "6": "VCP", "7": "GND",
      "8": "TMC_5V", "9": "GND", "10": "GND", "11": None, "12": None, "13": "GND", "14": "TMC_UART",
      "15": "+3V3", "16": "STEP", "17": "GND", "18": "GND", "19": "DIR", "20": "GND", "21": "OA2",
      "22": "+24V", "23": "BRA", "24": "OA1", "25": "GND", "26": "OB1", "27": "BRB", "28": "+24V",
      "29": "GND"}, (21.0, 29.5, 180), "ADI/Trinamic TMC2209-LA-T", block="drv", lcsc="C2971851")
part("C16", "C", "22nF 50V", "C0603", {"1": "CPO", "2": "CPI"}, (25.3, 29.25, 90), "0603 22nF 50V X7R (charge pump)", block="drv")
part("C17", "C", "2.2uF", "C0603", {"1": "TMC_5V", "2": "GND"}, (22.5, 24.7, 90), "0603 2.2uF 10V X5R", block="drv")
part("C18", "C", "100nF 50V", "C0603", {"1": "VCP", "2": "+24V"}, (25.3, 25.55, 0), "0603 100nF 50V X7R (VCP)", block="drv")
part("C19", "C", "100nF", "C0603", {"1": "+3V3", "2": "GND"}, (16.9, 27.3, 90), "0603 100nF (VCC_IO)", block="drv")
part("R15", "R", "0.11R", "R1206", {"1": "BRA", "2": "GND"}, (18.2, 34.4, 0),
     "1206 0.11R 1% 0.5W (sense A)", side="B", block="drv")
part("R16", "R", "0.11R", "R1206", {"1": "BRB", "2": "GND"}, (23.8, 34.4, 0),
     "1206 0.11R 1% 0.5W (sense B)", side="B", block="drv")
part("J2", "Conn_01x04", "MOTOR", "XH4", {"1": "OA2", "2": "OA1", "3": "OB1", "4": "OB2"}, (17.25, 37.8, 0),
     "JST B4B-XH-A (coil A = pins 1-2, coil B = pins 3-4)", block="drv")

for k, (x, y) in enumerate([(5.5, 5.5), (36.5, 5.5), (5.5, 36.5), (36.5, 36.5)]):
    part(f"H{k+1}", "MountingHole", "M3", "M3", {}, (x, y, 0), "", block="holes")

# ---------------------------------------------------------------------------
NETCLASSES = {   # name: (track width, clearance, via dia, via drill, nets)
    "Power24": (0.8, 0.25, 0.8, 0.4, ["VIN_RAW", "VIN_F", "VIN_P"]),
    "Motor": (0.4, 0.2, 0.8, 0.4, ["OA1", "OA2", "OB1", "OB2", "BRA", "BRB"]),
    "Power5": (0.5, 0.2, 0.6, 0.3, ["+5V", "5V_MCU", "SW"]),
    "Power3": (0.3, 0.15, 0.6, 0.3, ["+3V3"]),
}
DEFAULT_RULE = (0.2, 0.15, 0.6, 0.3)
PLANE_NETS = {"GND": "In1.Cu", "+24V": "In2.Cu"}

BLOCKS = [  # schematic blocks: (block, title, x, y)
    ("power", "POWER IN: XT30, 3A fuse, reverse-polarity PMOS Q1, soft-start PMOS Q3, SMAJ24A TVS, bulk", 20, 30),
    ("buck", "24V -> 5V BUCK: LMR51430Y 1.1 MHz, UVLO ~9V, MCU 5V feed via B5819W", 20, 130),
    ("mcu", "MCU: ESP32-C3 SuperMini, VM sense divider, ENN pull-up, 1k single-wire UART", 215, 30),
    ("can", "CAN: SN65HVD230, PESD1CAN, 120R jumper (last node only), 2x JST-GH in parallel", 215, 130),
    ("drv", "DRIVER: TMC2209 UART addr 0, 0.11R sense, JST-XH motor", 20, 205),
    ("enc", "ENCODER: AS5048A on the motor side, centred on the shaft", 262, 205),
    ("holes", "MOUNTING: NEMA17 31 mm, M3", 345, 30),
]
NOTES = [
    "DESIGN NOTES (v1.1)",
    "1. Pins: IO0 STEP, IO1 DIR, IO2 ENC_CS (strap, 10k pull-up), IO3 ENN, IO4 VM sense, IO5 CAN_RX, IO6 SCK, IO7 MOSI,",
    "   IO8 CAN_TX (strap, on-board LED), IO10 MISO, IO20 UART RX, IO21 UART TX via 1k. IO9 BOOT button, unused.",
    "2. SuperMini footprint: component side UP, USB-C to the board edge. 5V/GND/3V3/IO4..IO0 on the RIGHT row.",
    "   Check your module's silkscreen against the board silkscreen before soldering.",
    "3. TMC2209: MS1=MS2=GND (addr 0), CLK/SPREAD/STDBY/VREF=GND. Current set over UART. ENN pulled up.",
    "4. Sense 0.11R -> 1.77A RMS full scale. Thermal limit ~1.1A RMS still air (fit gap pad above that).",
    "5. Power 12-24V, never above 26V. TMC2209 VS operating max 29V.",
    "6. CAN 500k: close JP1 only on the last node. J3/J4 in parallel.",
    "7. 4-layer: F.Cu sig / In1 GND / In2 +24V / B.Cu sig.",
]
SILK = [  # (text, x, y, size, layer, bold)
    ("JOINT v1.1", 33.0, 39.6, 0.9, "F", True),
    ("A2 A1 B1 B2", 21.0, 34.8, 0.8, "F", False),
    ("TERM", 38.2, 21.6, 0.8, "B", False),
    ("MAGNET", 21.0, 15.2, 0.8, "B", False),
    ("Md Sazzadur Rahman 2026", 21.0, 40.8, 0.8, "B", False),
]


def all_nets():
    return sorted({n for p in PARTS for n in p["pins"].values() if n})


def net_map():
    from collections import defaultdict
    d = defaultdict(list)
    for p in PARTS:
        for pin, n in p["pins"].items():
            if n:
                d[n].append(f"{p['ref']}.{pin}")
    return d


if __name__ == "__main__":
    d = net_map()
    for n in sorted(d):
        flag = "  <-- single pin!" if len(d[n]) < 2 else ""
        print(f"{n:10s} {len(d[n]):3d} {' '.join(d[n][:9])}{' ...' if len(d[n]) > 9 else ''}{flag}")
    print(len(PARTS), "parts,", len(d), "nets")
