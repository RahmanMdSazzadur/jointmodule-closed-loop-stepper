// JointModule v1.1 firmware - ESP32-C3 SuperMini + TMC2209 + AS5048A + SN65HVD230 (CAN)
// Arduino-ESP32 core 3.x.  Closed-loop stepper joint: trapezoidal moves commanded over CAN, AS5048A supervises
// the motor and re-synchronises the step generator if steps are lost; stall -> following-error fault.
// USB-C serial console (115200) for bring-up: type 'help'.
#include <Arduino.h>
#include <SPI.h>
#include <Preferences.h>
#include <TMCStepper.h>
#include "driver/twai.h"
#include "soc/gpio_reg.h"
#include "config.h"
#include "jm_core.h"

using namespace jm;

// ----------------------------------------------------------------------------- objects / settings
TMC2209Stepper drv(&Serial1, R_SENSE, TMC_ADDR);
SPIClass encSPI(FSPI);
Preferences prefs;

struct Settings {
  uint8_t node = DEF_NODE_ID;
  uint16_t run_ma = DEF_RUN_MA;
  uint8_t hold_pct = DEF_HOLD_PCT;
  uint16_t gear_x100 = DEF_GEAR_X100;
  uint8_t invert = 0;
  uint32_t vmax_cdeg = DEF_VMAX_CDEG;
  uint32_t amax_cdeg = DEF_AMAX_CDEG;
  int32_t zero_counts = 0;             // encoder counts (motor shaft) that correspond to output 0
  uint16_t heartbeat_ms = 0;
  int8_t enc_sign = 0;
} cfg;

// ----------------------------------------------------------------------------- step generator (ISR)
static hw_timer_t *stepTimer = nullptr;
static volatile int32_t isr_vel_q16 = 0;      // microsteps per ISR tick, Q16.16
static volatile int32_t isr_steps = 0;        // microsteps emitted (signed)
static volatile uint32_t isr_acc = 0;
static volatile bool isr_step_level = false, isr_dir_fwd = true;

void IRAM_ATTR onStepTimer() {
  int32_t v = isr_vel_q16;
  if (v == 0) return;
  uint32_t mag = (uint32_t)(v > 0 ? v : -v);
  uint32_t acc = isr_acc + mag;
  if (acc >= 65536u) {                         // one microstep due
    acc -= 65536u;
    bool fwd = v > 0;
    if (fwd != isr_dir_fwd) {                  // DIR changes only between steps (setup time >> 20 ns)
      isr_dir_fwd = fwd;
      REG_WRITE(fwd ? GPIO_OUT_W1TS_REG : GPIO_OUT_W1TC_REG, 1UL << PIN_DIR);
      isr_acc = acc;
      return;                                  // step on the next tick
    }
    isr_step_level = !isr_step_level;          // dedge=1: every STEP edge is a microstep
    REG_WRITE(isr_step_level ? GPIO_OUT_W1TS_REG : GPIO_OUT_W1TC_REG, 1UL << PIN_STEP);
    isr_steps += fwd ? 1 : -1;
  }
  isr_acc = acc;
}

// ----------------------------------------------------------------------------- state
static Profile prof;
static Unwrap unwrap;
static int64_t enc_raw = 0;                    // motor-shaft encoder (unwrapped), 16384 / rev
static int8_t enc_sign = 0;                    // +1 / -1: encoder direction vs. step direction (0 = not calibrated)
inline int64_t encCounts() { return enc_raw * enc_sign; }
static bool enc_ok = false;
static int32_t enc_err_count = 0;
static int32_t step_offset = 0;                // isr_steps value that corresponds to encoder position 0
static float target_usteps = 0;                // in encoder frame (microsteps of the motor)
static bool enabled = false;
static uint8_t faults = 0;
static uint32_t vm_mv = 0;
static uint32_t drv_status = 0;
static uint32_t last_cmd_ms = 0;
static uint32_t resync_window_ms = 0;
static uint8_t resync_count = 0;
static float follow_err_usteps = 0;
static const float USTEP_PER_REV = MOTOR_STEPS * (float)DEF_MICROSTEPS;

inline float counts_to_usteps(int64_t c) { return (float)c * USTEP_PER_REV / 16384.f; }
inline float cdeg_to_usteps(int32_t cdeg) {    // output shaft centi-degrees -> motor microsteps
  return (float)cdeg / 36000.f * USTEP_PER_REV * cfg.gear_x100 / 100.f * (cfg.invert ? -1.f : 1.f);
}
inline int32_t usteps_to_cdeg(float u) {
  return (int32_t)lroundf(u / USTEP_PER_REV / (cfg.gear_x100 / 100.f) * 36000.f * (cfg.invert ? -1.f : 1.f));
}
inline float zero_usteps() { return counts_to_usteps(cfg.zero_counts); }

// ----------------------------------------------------------------------------- settings in flash
void loadSettings() {
  prefs.begin("joint", true);
  cfg.node = prefs.getUChar("node", DEF_NODE_ID);
  cfg.run_ma = prefs.getUShort("run_ma", DEF_RUN_MA);
  cfg.hold_pct = prefs.getUChar("hold", DEF_HOLD_PCT);
  cfg.gear_x100 = prefs.getUShort("gear", DEF_GEAR_X100);
  cfg.invert = prefs.getUChar("inv", 0);
  cfg.vmax_cdeg = prefs.getULong("vmax", DEF_VMAX_CDEG);
  cfg.amax_cdeg = prefs.getULong("amax", DEF_AMAX_CDEG);
  cfg.zero_counts = prefs.getLong("zero", 0);
  cfg.heartbeat_ms = prefs.getUShort("hb", 0);
  cfg.enc_sign = prefs.getChar("esign", 0);
  prefs.end();
  if (cfg.node < 1 || cfg.node > 63) cfg.node = DEF_NODE_ID;
  if (cfg.run_ma > 1700) cfg.run_ma = 1700;   // 0.11R sense resistors: 1.7 A RMS hard limit
  if (cfg.gear_x100 == 0) cfg.gear_x100 = 100;
}
void saveSettings() {
  prefs.begin("joint", false);
  prefs.putUChar("node", cfg.node); prefs.putUShort("run_ma", cfg.run_ma); prefs.putUChar("hold", cfg.hold_pct);
  prefs.putUShort("gear", cfg.gear_x100); prefs.putUChar("inv", cfg.invert);
  prefs.putULong("vmax", cfg.vmax_cdeg); prefs.putULong("amax", cfg.amax_cdeg);
  prefs.putLong("zero", cfg.zero_counts); prefs.putUShort("hb", cfg.heartbeat_ms);
  prefs.putChar("esign", cfg.enc_sign);
  prefs.end();
}
void applyLimits() {
  prof.vmax = fabsf(cdeg_to_usteps((int32_t)cfg.vmax_cdeg));
  prof.amax = fabsf(cdeg_to_usteps((int32_t)cfg.amax_cdeg));
  prof.vmax = fminf(prof.vmax, STEP_ISR_HZ * 0.45f);        // stay well inside the step generator
}

// ----------------------------------------------------------------------------- TMC2209
bool tmcInit() {
  Serial1.begin(115200, SERIAL_8N1, PIN_TMC_RX, PIN_TMC_TX);
  drv.begin();
  uint8_t r = drv.test_connection();          // 0 = OK
  drv.pdn_disable(true);                       // PDN_UART pin is UART
  drv.mstep_reg_select(true);                  // microsteps from register (MS1/MS2 are the address)
  drv.I_scale_analog(false);                   // current from IRUN/IHOLD only (VREF is tied to GND)
  drv.internal_Rsense(false);                  // external 0.11R
  drv.toff(4);
  drv.blank_time(24);
  drv.microsteps(DEF_MICROSTEPS);
  drv.intpol(true);                            // 256-microstep interpolation
  drv.dedge(true);                             // step on both STEP edges
  drv.en_spreadCycle(false);                   // StealthChop (quiet)
  drv.pwm_autoscale(true);
  drv.pwm_autograd(true);
  drv.TPOWERDOWN(20);                          // ~0.4 s to hold current
  drv.iholddelay(8);
  drv.rms_current(cfg.run_ma, cfg.hold_pct / 100.0f);
  return r == 0;
}

// ----------------------------------------------------------------------------- AS5048A
uint16_t encXfer(uint16_t w) {
  encSPI.beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE1));
  digitalWrite(PIN_ENC_CS, LOW);
  uint16_t r = encSPI.transfer16(w);
  digitalWrite(PIN_ENC_CS, HIGH);
  encSPI.endTransaction();
  delayMicroseconds(1);                        // tCSn high >= 350 ns
  return r;
}
bool encRead(uint16_t *a14) {                  // AS5048A answers the previous frame: send READ twice -> fresh angle
  encXfer(as5048_cmd_read(AS5048_REG_ANGLE));
  uint16_t f = encXfer(as5048_cmd_read(AS5048_REG_ANGLE));
  if (as5048_decode(f, a14)) return true;
  encXfer(as5048_cmd_read(AS5048_REG_CLRERR)); // clear the error flag
  return false;
}

// ----------------------------------------------------------------------------- encoder direction calibration
// Turns the motor ~9 deg forward and back open-loop and checks which way the encoder moved.
bool calibrate() {
  bool was = enabled;
  enabled = false;
  digitalWrite(PIN_TMC_EN, LOW);
  delay(50);
  uint16_t a;
  for (int i = 0; i < 3; i++) { if (encRead(&a)) enc_raw = unwrap.update(a); delay(1); }
  int64_t e0 = enc_raw;
  int32_t q = (int32_t)(800.0f / STEP_ISR_HZ * 65536.0f);      // 800 microsteps/s
  noInterrupts(); isr_vel_q16 = q; interrupts();
  for (int i = 0; i < 100; i++) { delay(1); if (encRead(&a)) enc_raw = unwrap.update(a); }
  noInterrupts(); isr_vel_q16 = 0; interrupts();
  delay(50);
  for (int i = 0; i < 3; i++) { if (encRead(&a)) enc_raw = unwrap.update(a); delay(1); }
  int64_t d = enc_raw - e0;
  noInterrupts(); isr_vel_q16 = -q; interrupts();                // go back
  for (int i = 0; i < 100; i++) { delay(1); if (encRead(&a)) enc_raw = unwrap.update(a); }
  noInterrupts(); isr_vel_q16 = 0; interrupts();
  digitalWrite(PIN_TMC_EN, HIGH);
  bool ok = llabs(d) > 150;                                      // expected ~410 counts for 80 microsteps
  if (ok) { cfg.enc_sign = d > 0 ? 1 : -1; enc_sign = cfg.enc_sign; saveSettings(); }
  else faults |= F_ENC_ERR;
  Serial.printf("calibration: encoder moved %lld counts -> %s\n", (long long)d,
                ok ? (cfg.enc_sign > 0 ? "direction +1 saved" : "direction -1 saved") : "FAILED (motor wiring / magnet?)");
  if (was && ok) enabled = false;
  return ok;
}

// ----------------------------------------------------------------------------- enable / disable
void setEnable(bool on) {
  if (on && !enabled && cfg.enc_sign == 0 && !calibrate()) on = false;   // first enable: learn encoder direction
  if (on && (faults & (F_DRV_FAULT | F_VM_LOW | F_ENC_ERR | F_FOLLOW_ERR))) on = false;
  if (on && !enabled) {                        // start from where the motor really is
    noInterrupts(); isr_vel_q16 = 0; interrupts();
    float pos = counts_to_usteps(encCounts());
    step_offset = isr_steps - (int32_t)lroundf(pos);
    prof.pos = pos; prof.vel = 0; target_usteps = pos;
  }
  if (!on) { noInterrupts(); isr_vel_q16 = 0; interrupts(); prof.vel = 0; }
  enabled = on;
  digitalWrite(PIN_TMC_EN, on ? LOW : HIGH);
}

// ----------------------------------------------------------------------------- CAN
void canInit() {
  twai_general_config_t g = TWAI_GENERAL_CONFIG_DEFAULT((gpio_num_t)PIN_CAN_TX, (gpio_num_t)PIN_CAN_RX, TWAI_MODE_NORMAL);
  g.rx_queue_len = 16; g.tx_queue_len = 8;
  twai_timing_config_t t = TWAI_TIMING_CONFIG_500KBITS();
  twai_filter_config_t f = TWAI_FILTER_CONFIG_ACCEPT_ALL();
  if (twai_driver_install(&g, &t, &f) == ESP_OK) twai_start();
}
void canSend(uint16_t id, const uint8_t *d, uint8_t n) {
  twai_message_t m = {};
  m.identifier = id; m.data_length_code = n;
  memcpy(m.data, d, n);
  twai_transmit(&m, 0);                        // non-blocking; dropped if the bus is busy
}
void sendStatus() {
  Status s;
  float pos = counts_to_usteps(encCounts()) - zero_usteps();
  s.pos_cdeg = usteps_to_cdeg(pos);
  s.vel_ddeg_s = (int16_t)constrain(usteps_to_cdeg(prof.vel) / 10, -32767, 32767);
  s.flags = faults | (enabled ? F_ENABLED : 0) | (fabsf(prof.vel) > 0.5f ? F_MOVING : 0);
  s.follow_err_ddeg = (uint8_t)constrain(fabsf(follow_err_usteps) * 3600.f / USTEP_PER_REV, 0, 255);
  uint8_t d[8]; pack_status(s, d);
  canSend(id_status(cfg.node), d, 8);
}
void sendTelemetry() {
  uint8_t d[8];
  put_u16(d, (uint16_t)vm_mv); put_u16(d + 2, cfg.run_ma); put_u32(d + 4, drv_status);
  canSend(id_telem(cfg.node), d, 8);
}
void handleCmd(const uint8_t *d, uint8_t n) {
  if (n < 1) return;
  last_cmd_ms = millis();
  faults &= ~F_TIMEOUT;
  switch (d[0]) {
    case CMD_ENABLE: setEnable(n > 1 && d[1]); break;
    case CMD_TARGET: if (n >= 5) target_usteps = cdeg_to_usteps(get_i32(d + 1)) + zero_usteps(); break;
    case CMD_VMAX: if (n >= 5) { cfg.vmax_cdeg = get_u32(d + 1); applyLimits(); } break;
    case CMD_AMAX: if (n >= 5) { cfg.amax_cdeg = get_u32(d + 1); applyLimits(); } break;
    case CMD_CURRENT:
      if (n >= 4) {
        cfg.run_ma = min<uint16_t>(get_u16(d + 1), 1700); cfg.hold_pct = min<uint8_t>(d[3], 100);
        drv.rms_current(cfg.run_ma, cfg.hold_pct / 100.0f); saveSettings();
      }
      break;
    case CMD_ZERO: cfg.zero_counts = (int32_t)encCounts(); target_usteps = counts_to_usteps(encCounts()); saveSettings(); break;
    case CMD_STOP: target_usteps = prof.pos + copysignf(prof.vel * prof.vel / (2 * prof.amax), prof.vel); break;
    case CMD_GET_STATUS: sendStatus(); sendTelemetry(); break;
    case CMD_SET_ID: if (n >= 2 && d[1] >= 1 && d[1] <= 63) { cfg.node = d[1]; saveSettings(); } break;
    case CMD_CLEAR_FAULT: faults = 0; enc_err_count = 0; break;
    case CMD_GEAR: if (n >= 4) { cfg.gear_x100 = max<uint16_t>(get_u16(d + 1), 1); cfg.invert = d[3] ? 1 : 0; applyLimits(); saveSettings(); } break;
    case CMD_HEARTBEAT: if (n >= 3) { cfg.heartbeat_ms = get_u16(d + 1); saveSettings(); } break;
  }
}
void canPoll() {
  twai_message_t m;
  while (twai_receive(&m, 0) == ESP_OK) {
    if (m.extd || m.rtr) continue;
    if (m.identifier == id_cmd(cfg.node) || m.identifier == id_cmd(0)) handleCmd(m.data, m.data_length_code);
  }
  twai_status_info_t st;
  if (twai_get_status_info(&st) == ESP_OK && st.state == TWAI_STATE_BUS_OFF) twai_initiate_recovery();
  else if (twai_get_status_info(&st) == ESP_OK && st.state == TWAI_STATE_STOPPED) twai_start();
}

// ----------------------------------------------------------------------------- 1 kHz control loop
void control(float dt) {
  uint16_t a14;
  if (encRead(&a14)) { enc_raw = unwrap.update(a14); enc_ok = true; enc_err_count = 0; }
  else if (++enc_err_count > 20) { faults |= F_ENC_ERR; setEnable(false); }
  if (!enabled) return;

  float v = prof.step(target_usteps, dt);
  int32_t emitted = isr_steps - step_offset;               // microsteps sent, encoder frame
  float enc_u = counts_to_usteps(encCounts());
  follow_err_usteps = (float)emitted - enc_u;              // + = motor behind the step count
  // lost steps (> 2 full steps behind/ahead): resync the generator to the real shaft position, profile carries on
  if (fabsf(follow_err_usteps) > 2.0f * DEF_MICROSTEPS) {
    step_offset = isr_steps - (int32_t)lroundf(enc_u);
    prof.pos = enc_u;
    if (millis() - resync_window_ms > 300) { resync_window_ms = millis(); resync_count = 0; }
    if (++resync_count >= 5) {                             // keeps slipping: stalled / blocked joint
      faults |= F_FOLLOW_ERR; setEnable(false); return;
    }
  }
  // at standstill: pull a residual error (> half a full step) back in, so the joint ends exactly on target
  static uint16_t still_ms = 0;
  if (v == 0 && fabsf(follow_err_usteps) > 0.5f * DEF_MICROSTEPS) {
    if (++still_ms > 100) { step_offset = isr_steps - (int32_t)lroundf(enc_u); still_ms = 0; }
  } else still_ms = 0;
  // feed-forward velocity + position correction so the emitted steps track the planned position
  emitted = isr_steps - step_offset;
  float vcmd = v + 50.0f * (prof.pos - (float)emitted);
  vcmd = constrain(vcmd, -STEP_ISR_HZ * 0.5f, STEP_ISR_HZ * 0.5f);
  int32_t q = (int32_t)(vcmd / STEP_ISR_HZ * 65536.0f);
  noInterrupts(); isr_vel_q16 = q; interrupts();
}

// ----------------------------------------------------------------------------- slow housekeeping (10 Hz)
void housekeeping() {
  static float vm_f = 0;
  float v = analogReadMilliVolts(PIN_VSENSE) * VSENSE_RATIO;
  vm_f = vm_f == 0 ? v : vm_f * 0.5f + v * 0.5f;       // ~0.2 s response
  vm_mv = (uint32_t)vm_f;
  if (vm_mv < VM_MIN_MV || vm_mv > VM_MAX_MV) { faults |= F_VM_LOW; setEnable(false); }
  else if (!enabled) faults &= ~F_VM_LOW;
  drv_status = drv.DRV_STATUS();
  if (drv_status & 0x01) {                                 // otpw: 120 C pre-warning -> derate 20 %
    if (!(faults & F_DRV_OTPW)) drv.rms_current(cfg.run_ma * 8 / 10, cfg.hold_pct / 100.0f);
    faults |= F_DRV_OTPW;
  } else if (faults & F_DRV_OTPW) {
    drv.rms_current(cfg.run_ma, cfg.hold_pct / 100.0f); faults &= ~F_DRV_OTPW;
  }
  if (drv_status & 0x3E) { faults |= F_DRV_FAULT; setEnable(false); }   // ot, short to GND / supply
  if (enabled && cfg.heartbeat_ms && millis() - last_cmd_ms > cfg.heartbeat_ms) {
    faults |= F_TIMEOUT; target_usteps = prof.pos;           // hold position, stay enabled
  }
}

// ----------------------------------------------------------------------------- USB console
void printStatus() {
  float pos = counts_to_usteps(encCounts()) - zero_usteps();
  Serial.printf("node %u | %s | pos %.2f deg | target %.2f deg | follow err %.1f usteps | VM %.2f V | I %u mA hold %u%% | "
                "faults 0x%02X | DRV_STATUS 0x%08lX | enc %s\n",
                cfg.node, enabled ? "ENABLED" : "disabled", usteps_to_cdeg(pos) / 100.0f,
                usteps_to_cdeg(target_usteps - zero_usteps()) / 100.0f, follow_err_usteps, vm_mv / 1000.0f,
                cfg.run_ma, cfg.hold_pct, faults, (unsigned long)drv_status, enc_ok ? "ok" : "ERROR");
}
void console() {
  static String line;
  while (Serial.available()) {
    char c = Serial.read();
    if (c != '\n' && c != '\r') { line += c; continue; }
    line.trim();
    if (!line.length()) continue;
    int sp = line.indexOf(' ');
    String cmd = sp < 0 ? line : line.substring(0, sp);
    float arg = sp < 0 ? 0 : line.substring(sp + 1).toFloat();
    if (cmd == "help") Serial.println("status | en | dis | move <deg> | cur <mA> | hold <%> | gear <ratio> | inv <0/1> | "
                                      "vmax <deg/s> | amax <deg/s2> | zero | id <1-63> | clear | cal | tmc");
    else if (cmd == "status") printStatus();
    else if (cmd == "en") setEnable(true);
    else if (cmd == "dis") setEnable(false);
    else if (cmd == "move") target_usteps = cdeg_to_usteps((int32_t)(arg * 100)) + zero_usteps();
    else if (cmd == "cur") { cfg.run_ma = constrain((int)arg, 100, 1700); drv.rms_current(cfg.run_ma, cfg.hold_pct / 100.0f); saveSettings(); }
    else if (cmd == "hold") { cfg.hold_pct = constrain((int)arg, 0, 100); drv.rms_current(cfg.run_ma, cfg.hold_pct / 100.0f); saveSettings(); }
    else if (cmd == "gear") { cfg.gear_x100 = max(1, (int)(arg * 100)); applyLimits(); saveSettings(); }
    else if (cmd == "inv") { cfg.invert = arg != 0; saveSettings(); }
    else if (cmd == "vmax") { cfg.vmax_cdeg = (uint32_t)(arg * 100); applyLimits(); saveSettings(); }
    else if (cmd == "amax") { cfg.amax_cdeg = (uint32_t)(arg * 100); applyLimits(); saveSettings(); }
    else if (cmd == "zero") { cfg.zero_counts = (int32_t)encCounts(); target_usteps = counts_to_usteps(encCounts()); saveSettings(); }
    else if (cmd == "id") { if (arg >= 1 && arg <= 63) { cfg.node = (uint8_t)arg; saveSettings(); } }
    else if (cmd == "clear") { faults = 0; enc_err_count = 0; }
    else if (cmd == "cal") { setEnable(false); calibrate(); }
    else if (cmd == "tmc") Serial.printf("TMC2209 link %s, IOIN 0x%08lX, DRV_STATUS 0x%08lX, current %u mA\n",
                                        drv.test_connection() == 0 ? "OK" : "FAIL", (unsigned long)drv.IOIN(),
                                        (unsigned long)drv.DRV_STATUS(), drv.rms_current());
    else Serial.println("? (type help)");
    line = "";
  }
}

// ----------------------------------------------------------------------------- setup / loop
void setup() {
  pinMode(PIN_TMC_EN, OUTPUT); digitalWrite(PIN_TMC_EN, HIGH);   // driver off first
  pinMode(PIN_STEP, OUTPUT); digitalWrite(PIN_STEP, LOW);
  pinMode(PIN_DIR, OUTPUT); digitalWrite(PIN_DIR, HIGH);
  pinMode(PIN_ENC_CS, OUTPUT); digitalWrite(PIN_ENC_CS, HIGH);
  Serial.begin(115200);
  analogReadResolution(12);
  analogSetPinAttenuation(PIN_VSENSE, ADC_11db);
  loadSettings();
  applyLimits();
  encSPI.begin(PIN_ENC_SCK, PIN_ENC_MISO, PIN_ENC_MOSI, -1);
  uint16_t a; encRead(&a); delay(1);
  for (int i = 0; i < 4; i++) { if (encRead(&a)) enc_raw = unwrap.update(a); delay(1); }
  enc_sign = cfg.enc_sign ? cfg.enc_sign : 1;
  bool tmc_ok = tmcInit();
  if (!tmc_ok) faults |= F_DRV_FAULT;
  canInit();
  stepTimer = timerBegin(1000000);                               // 1 MHz timer clock
  timerAttachInterrupt(stepTimer, &onStepTimer);
  timerAlarm(stepTimer, 1000000 / STEP_ISR_HZ, true, 0);
  delay(200);
  Serial.printf("\nJointModule v1.1  node %u  TMC2209 %s  AS5048A %s\n", cfg.node, tmc_ok ? "OK" : "NOT FOUND",
                enc_ok ? "OK" : "check magnet");
  last_cmd_ms = millis();
}

void loop() {
  static uint32_t t_ctl = micros(), t_slow = millis(), t_stat = millis();
  uint32_t now = micros();
  if (now - t_ctl >= 1000000 / CONTROL_HZ) {
    float dt = (now - t_ctl) * 1e-6f;
    t_ctl = now;
    control(dt);
  }
  canPoll();
  console();
  if (millis() - t_slow >= 100) { t_slow = millis(); housekeeping(); sendTelemetry(); }
  if (millis() - t_stat >= (enabled ? 10u : 100u)) { t_stat = millis(); sendStatus(); }
}
