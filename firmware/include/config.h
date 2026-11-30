// config.h - pin map and defaults for the JointModule v1.1 board (ESP32-C3 SuperMini)
#pragma once

// ---- pins (match JointModule v1.1 schematic / tools/design.py) ----
#define PIN_STEP      0    // IO0  -> TMC2209 STEP (dedge mode: every edge = one microstep)
#define PIN_DIR       1    // IO1  -> TMC2209 DIR
#define PIN_CAN_RX    5    // IO5  <- SN65HVD230 R  (v1.1: moved off strap pin IO2)
#define PIN_TMC_EN    3    // IO3  -> TMC2209 ENN (active low, 10k pull-up keeps driver off at boot)
#define PIN_VSENSE    4    // IO4  <- VM via 100k/10k divider (ADC1)
#define PIN_ENC_CS    2    // IO2  -> AS5048A CSn (strap pin; R14 10k pull-up keeps it HIGH at reset)
#define PIN_ENC_SCK   6    // IO6  -> AS5048A CLK
#define PIN_ENC_MOSI  7    // IO7  -> AS5048A MOSI
#define PIN_CAN_TX    8    // IO8  -> SN65HVD230 D  (on-board blue LED flickers with CAN traffic)
#define PIN_ENC_MISO  10   // IO10 <- AS5048A MISO
#define PIN_TMC_RX    20   // IO20 <- PDN_UART (direct)
#define PIN_TMC_TX    21   // IO21 -> 1k -> PDN_UART (single-wire UART)

// ---- hardware constants ----
#define R_SENSE        0.11f    // ohm, R15/R16
#define TMC_ADDR       0        // MS1 = MS2 = GND
#define VSENSE_RATIO   11.0f    // (100k + 10k) / 10k
#define VM_MIN_MV      9000     // below this the driver is disabled (UVLO of the 5V buck is 9.0 V)
#define VM_MAX_MV      27500    // above this: over-voltage flag + disable (TMC2209 operating max 29 V)

// ---- defaults (changeable over CAN / USB console, stored in flash) ----
#define DEF_NODE_ID      1
#define DEF_CAN_BITRATE  500000
#define DEF_RUN_MA       900     // RMS. Thermal limit (still air, motor 50C): ~1.1 A. With a 3 mm gap pad to the motor: ~1.6 A
#define DEF_HOLD_PCT     50
#define DEF_MICROSTEPS   16
#define MOTOR_STEPS      200     // 1.8 deg motor
#define DEF_GEAR_X100    100     // 1:1 (set e.g. 2000 for a 20:1 gearbox)
#define DEF_VMAX_CDEG    36000   // 360 deg/s output
#define DEF_AMAX_CDEG    180000  // 1800 deg/s^2 output
#define FOLLOW_ERR_DEG   7.2f    // motor-shaft degrees (= 4 full steps) before a following-error fault
#define STEP_ISR_HZ      40000   // step generator rate -> max 40k microsteps/s (12.5 rev/s at 16x)
#define CONTROL_HZ       1000    // profile + encoder loop

// ---- compile-time guard: this firmware is for the v1.1 board only ----
static_assert(PIN_CAN_RX == 5 && PIN_ENC_CS == 2, "pin map must match the JointModule v1.1 board");
