# JointModule: a CAN closed-loop stepper driver for NEMA 17

![KiCad](https://img.shields.io/badge/KiCad-10-blue)
![Board](https://img.shields.io/badge/PCB-4%20layers%2C%2042%20x%2042%20mm-informational)
![DRC](https://img.shields.io/badge/DRC-0%20violations%2C%20nothing%20ignored-brightgreen)
![DFM](https://img.shields.io/badge/NextPCB%20DFM-all%20checks%20pass-brightgreen)
![Firmware tests](https://img.shields.io/badge/firmware%20host%20tests-32%2F32-brightgreen)

A small board that bolts onto the back of a NEMA 17 stepper motor and turns it into a smart joint for my robot arm. The main controller sends a position over two CAN wires; the module drives the motor with a TMC2209 and checks the real shaft angle with a magnetic encoder, so lost steps get corrected. The idea comes from the MKS SERVO42D.

> **Status:** design finished and checked. KiCad DRC is clean with every check enabled, the fab's DFM check passes and the firmware builds and passes its host tests. **The board has not been manufactured or tested on hardware yet.**

| Top | Bottom (motor side) |
| --- | --- |
| ![Top render](images/render-top.png) | ![Bottom render](images/render-bottom.png) |

*KiCad 10 raytraced renders. The ESP32-C3 SuperMini plugs into the two 8-pin header rows and is not modelled. The AS5048A encoder sits on the bottom, centred under the motor shaft magnet.*

## Specs

| | |
| --- | --- |
| Size | 42 × 42 mm, 4 layers (signal / GND / +24 V / signal), M3 holes on the 31 mm NEMA 17 pattern |
| Supply | 12–24 V through an XT30, 3 A fuse, reverse-polarity and soft-start MOSFETs, SMAJ24A TVS |
| Logic | ESP32-C3 SuperMini, 5 V from an LMR51430 buck (stays off below about 9 V) |
| Motor driver | TMC2209, current and microstepping set over UART, about 1.1 A RMS without a heatsink |
| Encoder | AS5048A, 14-bit absolute, read at 1 kHz over SPI |
| Bus | CAN 500 kbit/s (SN65HVD230), two JST-GH connectors for daisy-chaining, switchable 120 Ω terminator |
| Parts | 57, all SMD except the connectors and headers |

## How it is wired

![Connection diagram](images/connection-diagram.png)

The full interactive version, with a clickable component map and the complete parts list, is in [hardware/docs/JointModule-v1.1-documentation.html](hardware/docs/JointModule-v1.1-documentation.html) (download and open it in a browser).

## How the project went

**1. A sketch and a reference product.** It started as a hand-drawn block diagram: ESP32-C3 SuperMini, TMC2209, AS5048A and a CAN transceiver, all on a board the size of the motor. I studied the MKS SERVO42D (38 × 38 mm, 14-bit encoder, CAN, 12–24 V) to see what a finished product in this class looks like, then drew v1.0 in KiCad.

**2. Reviewing v1.0 found problems that would have killed the first board.** Going through every pin against the datasheets turned up six issues ([full list](hardware/REVIEW.md)). The worst two:
- The SuperMini footprint was mirrored. On the real module, 5V, GND and 3V3 are on the right-hand row; v1.0 had them on the left, so 5 V would have gone straight into GPIO pins at first power-up.
- CAN RX was on IO2, a boot strapping pin that must be high at reset. Any node holding the bus during a reset would have stopped this board from booting. CAN RX moved to IO5, and IO2 became the encoder chip-select, which already has a pull-up.

Smaller fixes: the TVS diode had almost no margin under the TMC2209's 29 V limit (SMAJ26A to SMAJ24A), two high-frequency bypass capacitors were missing, and some parts overlapped.

**3. KiCad 10 with nothing ignored.** Opening the board in KiCad 10 with every ERC and DRC check switched on gave a long list of errors and warnings. I fixed them one by one instead of silencing any. Two were real: the XT30 power connector had 24 V on the wrong pin (the footprint marks pad 2 as +), and the JST-GH mounting tabs had no net. The rest were 193 net names that differed between schematic and PCB, 80 silkscreen texts below 0.8 mm, outdated footprints and missing part fields. End result: ERC 0, DRC 0 violations, 0 unconnected pads, 0 schematic-parity issues.

**4. Firmware to match the board.** Moving CAN RX meant the firmware pin map had to change too (a v1.0 build would never talk CAN on this board). The firmware runs a trapezoidal move profile from a 40 kHz timer, reads the encoder at 1 kHz and resyncs if the motor slips. The real `main.cpp` runs against a simulated board in 32 host tests, including recovering 6 lost steps, a stalled joint and a supply brown-out. The ESP32-C3 build uses 29 % of flash.

**5. The fab's DFM check.** KiCad's DRC only checks my own rules. Uploading the Gerbers to NextPCB's HQDFM showed four checks below what the factory recommends:

![DFM before and after](images/dfm-before-after.png)

| HQDFM result | Cause | Fix |
| --- | --- | --- |
| Drill size, 1 fail | 25 thermal vias under the TMC2209 at 0.2 mm | 16 vias at 0.3 mm (about the same copper barrel area for heat) |
| SMD pad spacing, 28 fails | All 28 TMC2209 pins 0.20 mm from the oversized centre pad | Centre pad 3.6 mm, matching the chip's own 3.6–3.8 mm die pad |
| Drill to copper, 16 fails | 4 mounting holes × 4 copper layers, planes 0.25 mm from the hole | Copper pulled back from the holes by a project DRC rule |
| Silkscreen, 1 fail | The XT30's "+" mark sat 0.014 mm from a capacitor pad | Mark moved; it still sits beside the + pin |

Two side effects: the quote for 5 boards dropped from $49.37 to $12.99 once the 0.2 mm holes were gone, and checking the mounting holes found a 5 V track running under a screw head, where a scraped solder mask could short it to the motor frame. That track was rerouted.

## Repository layout

```
hardware/   KiCad 10 project (schematic, 4-layer PCB, project footprints, DRC rules)
  fab/      Gerbers + drill (zip and loose), BOM, pick-and-place files
  docs/     schematic PDF, DRC report, interactive documentation page
  REVIEW.md every problem found and how it was fixed
firmware/   PlatformIO project for the ESP32-C3, host tests, prebuilt binaries, CAN test tool
images/     renders and diagrams used in this README
```

## Build and flash

- **Order the PCB:** upload `hardware/fab/JointModule-v1.1-gerbers.zip` (4 layers, 1.6 mm). For assembly, add `JointModule-BOM.csv` and the two `-pos.csv` files and let the factory add break-away rails, since the board is smaller than 7 × 7 cm.
- **Flash the firmware:** either `pio run -t upload` in `firmware/`, or write `firmware/build/JointModule-v1.1-factory.bin` at address 0x0 with esptool or [esptool-js](https://espressif.github.io/esptool-js/).
- **Bring it up in stages:** inspect, check for shorts, power at 12 V with a current limit, check the 5 V rail, flash over USB, then add the motor. Details in [firmware/README.md](firmware/README.md).

## Next steps

1. Order the boards and assemble the first one.
2. Bring-up on the bench: power stage, UART to the TMC2209, encoder readings, closed-loop moves.
3. Measure the real driver temperature and decide whether a thermal pad to the motor end cap is needed.
4. Connect several modules on one CAN bus to the robot arm controller.


## Contributors

- **Abu Saimoom** ([@do-it-gif](https://github.com/do-it-gif) · [LinkedIn](https://www.linkedin.com/in/abu-saimoom/)) created the initial JointModule schematic as his first design. Abu and Md Sazzadur Rahman refined it together before Sazzadur developed the rest of the design in KiCad.
