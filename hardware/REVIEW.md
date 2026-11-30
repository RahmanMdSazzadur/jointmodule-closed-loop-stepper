# JointModule v1.1: design review and fixes

Reference product: **MKS SERVO42D**. Its published specs:
- Board and MCU: 38 × 38 mm board, N32L403 Cortex-M4.
- Power stage: 8 discrete AP4008QD MOSFETs (40 V / 20 A), driving the motor as 4 half bridges.
- Encoder and control: 14-bit magnetic encoder, FOC.
- Ratings: 12–24 V supply, 0–3 A motor current, up to 3000 RPM, 1–256 microsteps.
- Interfaces: RS485 or CAN (125k–1M), STEP/DIR/EN.
- Details from the MKS manual:
  - The 120 Ω terminator is only needed on multi-node buses.
  - Motor coil resistance must be under 10 Ω.
  - Re-calibrate after any rewiring.

JointModule follows the same idea on 42 × 42 mm with an ESP32-C3 SuperMini, a TMC2209 (integrated MOSFETs, so less current: about 1.1 A RMS in still air), an AS5048A encoder and an SN65HVD230 CAN transceiver.

## Problems found in v1.0 and how each was fixed

| # | Problem in v1.0 | Risk | Fix in v1.1 |
|---|---|---|---|
| 1 | **ESP32-C3 SuperMini footprint mirrored.** v1.0 put 5V at the top-left. On the real module (component side up, USB-C toward the board edge), 5V/GND/3V3/IO4..IO0 are on the **right** row. | 5 V, or worse, lands on IO pins: **destroys the ESP32 at first power-up** | New footprint: pins 1–8 (5V, GND, 3V3, IO4, IO3, IO2, IO1, IO0) on the right row, pins 9–16 (IO5..IO10, IO20, IO21) on the left. Every pad is labelled on the silkscreen. |
| 2 | **CAN RX on IO2**, a boot strapping pin that must be HIGH at reset | A node holding the bus dominant during reset stops this board from booting | IO2 is now **AS5048A CSn**, held HIGH by its 10k pull-up (R14). **CAN RX moved to IO5.** |
| 3 | TVS **SMAJ26A**: breakdown 28.9 V minimum | Almost no margin below the TMC2209's 29 V VS limit | **SMAJ24A**: breakdown 26.7 V minimum |
| 4 | No HF bypass at the buck VIN pin; none on the SuperMini 5V pin | Switching noise, ringing on hot-plug | **C22** 100 nF / 50 V at U2 VIN; **C23** 100 nF at the A1 5V pin |
| 5 | Board routed by a custom router and checked only in KiCad 7, without zones refilled. Unfilled zones show up as "unconnected" in KiCad 10. | Can look unconnected or shorted | Fully re-routed; planes and pours filled before saving |
| 6 | Courtyard overlaps: C12/A1, C17 and C18/U1, R14/U4 | Assembly clash | Parts moved |

## Checked against the datasheets: no change needed
- **TMC2209 QFN28** (rev 1.08): pins 1 OB2 … 7 SPREAD, 8 5VOUT, 20 STDBY, 25 NC, 29 EP. Charge pump 22 nF CPO–CPI, 100 nF VCP–VS, 2.2 µF on 5VOUT, MS1/MS2 to GND (UART address 0), ENN pulled up.
- **AS5048A**: only TEST pin 5 goes to GND; pins 6–10 stay open, as the datasheet requires. VDD3V and VDD5V are tied together for 3.3 V operation.
- **Reverse polarity and soft-start**: Q1 has D=input, S=load with a 12 V zener gate clamp. Q3 is a soft-start PMOS with a Miller ramp. Both are correct.
- **LMR51430Y**: pins 1 GND, 2 SW, 3 VIN, 4 FB, 5 EN, 6 CB. FB divider 100k / 13.7k gives 4.98 V; UVLO is about 9 V.
- **SN65HVD230**: Rs is tied to GND (high-speed mode). PESD1CAN protects CANH/CANL.

## Verification (KiCad 7 engine, first pass)
- Schematic vs design: 186 pins, **0 mismatches**.
- Schematic vs PCB: **0 mismatches**.
- DRC: **0 violations, 0 unconnected pads**, after filling the In1 GND, In2 +24V and F/B GND pours.
- Routing: 305 tracks, 76 vias. Motor, power and plane-stub tracks are widened (motor up to 0.6 mm) wherever clearance allows.

## Final check in KiCad 10 (on the PC)
Every ERC and DRC check is set to Error or Warning; nothing is ignored. Results: ERC 0, DRC 0 violations, 0 unconnected pads, 0 schematic-parity issues (see docs/JointModule-DRC.rpt).

Fixed during the KiCad 10 pass:
| # | Issue | Fix |
|---|---|---|
| 7 | **XT30 polarity reversed**: the footprint marks pad 2 "+" (chamfered housing corner), v1.0/v1.1 had 24 V on pad 1 | Pad 2 = VIN, pad 1 = GND; connector rotated 180 degrees so the copper didn't move |
| 8 | 193 net names differed between schematic (`/GND`) and PCB (`GND`) | Global labels in the schematic |
| 9 | Unused pins had no net on the PCB, footprints missing MPN/LCSC fields, BOM flags differed | Synced with Update PCB from Schematic |
| 10 | 80 silkscreen texts under 0.8 mm, 45 over pads, 30 overlapping | All text 0.8 mm; references re-placed by tools/silk_place.py |
| 11 | 51 footprints older than the KiCad 10 library, 2 old WRL 3D models | Updated from the KiCad 10 library (text kept, 3D models reset) |
| 12 | Solder jumper JP1 flagged as a mask bridge | Library setting "allow bridged solder mask" restored |
| 13 | JST-GH mounting pads (J3/J4 MP) had no net | Symbol gained an MP pin tied to GND |

Note: U1 now uses the project footprint from #14-15 (board pad count 220).

## Fab DFM check (NextPCB HQDFM) and fixes
HQDFM found 0 urgent issues but 4 checks below its recommended values. Each one was traced on the board and fixed:

| # | HQDFM result | Cause | Fix |
|---|---|---|---|
| 14 | Drill size: 1 fail | 25 thermal vias under U1 at 0.2 mm drill | Project footprint `JointModule:TMC2209_QFN-28-1EP_5x5mm_P0.5mm_EP3.6mm_ThermalVias_0.3mm`: 16 vias, 0.3 mm drill / 0.6 mm pad, 0.9 mm pitch (about the same total barrel area) |
| 15 | SMD pad spacing: 28 fails | All 28 U1 pins 0.20 mm from the 3.75 mm exposed pad | Exposed pad land 3.6 mm (TMC2209 die pad is 3.6-3.8 mm, datasheet rev 1.08): pin gap now 0.275 mm. Paste 3x3 squares, about 70 % coverage |
| 16 | Drill to copper: 16 fails | 4 M3 holes x 4 copper layers, planes 0.25 mm from the hole | `JointModule.kicad_dru`: copper 0.5 mm from NPTH holes, only GND within 1.3 mm (screw head / motor end cap) |
| 17 | Silkscreen: 1 fail | The "+" polarity mark of the XT30 (J1) footprint was 0.014 mm from C22's pad opening (every other silk item is 0.175 mm or more away). First guess, 0.12 mm library outlines, did not clear it | "+" moved 0.9 mm left / 0.4 mm up, still beside the + pin (0.94 mm from the nearest pad opening). Silk lines are also 0.15 mm now |

Found while checking #16: the +5V track ran 0.25 mm from H1 and 5V_MCU 0.5 mm from H2, under the screw head. Both rerouted on B.Cu (now 1.9 mm and 1.65 mm from the hole edge).
After the fixes: DRC 0 violations, 0 unconnected, 0 parity issues, no ignored checks.

## Files
- `fab/JointModule-v1.1-gerbers.zip`: Gerbers + Excellon drill from KiCad 10 (4 layers)
- `fab/JointModule-BOM.csv`, `fab/JointModule-top-pos.csv`, `fab/JointModule-bottom-pos.csv`
- `docs/JointModule-schematic.pdf`, `docs/JointModule-DRC.rpt`
- `tools/design.py` (netlist and part list), `tools/silk_place.py` (reference placer for the KiCad Scripting Console)

## Before you build one
1. ~~Firmware pin change~~ done: `joint_firmware` builds for v1.1 (`CAN_RX = 5`, `ENC_CS = 2`).
2. Check the XT30: + should be at the chamfered corner of the housing.
3. Before soldering the SuperMini, compare your module's printed pin labels with the board silkscreen. Some clones, such as the white Elecrow version, use a different order.
4. Thermal: above about 1.1 A RMS, fit a thermal pad from under U1 to the motor end cap.
