// Software-in-the-loop test: the REAL firmware (src/main.cpp) runs against a simulated board:
// 40 kHz timer ISR, STEP/DIR pins -> simulated stepper rotor, AS5048A frames with parity, CAN bus queues,
// TMC2209 status, VM supply.  Build: g++ -std=c++17 -O2 -Itest/stubs -Iinclude test/sil_test.cpp -o sil && ./sil
#include "../src/main.cpp"
#include <map>
#include <deque>
#include <vector>

HardwareSerial Serial, Serial1;
namespace sim {
uint64_t now_us = 0;
int pin_level[32] = {0};
uint32_t vm_mv = 24000;
uint32_t drv_status = 0;
uint16_t drv_ma = 0;
std::map<std::string, long long> nvs;
std::deque<twai_message_t> can_rx, can_tx;
static void (*isr)(void) = nullptr;
static uint64_t period_us = 25, next_isr = 25;
// motor / encoder model
double rotor_u = 0;          // rotor position in microsteps (3200 / rev)
int motor_dir = 1;           // +1: DIR high turns the rotor positive
int enc_dir = 1;             // encoder direction vs rotor
bool stalled = false;
long steps_seen = 0;
uint16_t enc_pending = 0;
int enc_noise = 2;

void reg_write(int reg, uint32_t mask) {
  for (int p = 0; p < 32; p++) {
    if (!(mask & (1u << p))) continue;
    int nv = reg == GPIO_OUT_W1TS_REG ? 1 : 0;
    if (p == PIN_STEP && nv != pin_level[p] && pin_level[PIN_TMC_EN] == 0) {     // dedge: each edge = microstep
      steps_seen++;
      if (!stalled) rotor_u += (pin_level[PIN_DIR] ? 1 : -1) * motor_dir;
    }
    pin_level[p] = nv;
  }
}
void advance(uint64_t us) {
  uint64_t end = now_us + us;
  while (next_isr <= end) { now_us = next_isr; if (isr) isr(); next_isr += period_us; }
  now_us = end;
}
uint16_t enc_transfer(uint16_t w) {
  uint16_t reply = enc_pending;                         // AS5048A answers the PREVIOUS command
  double counts = rotor_u * enc_dir * 16384.0 / 3200.0 + (rand() % (2 * enc_noise + 1) - enc_noise);
  long c = lround(counts) % 16384; if (c < 0) c += 16384;
  uint16_t f = (uint16_t)c;
  f |= jm::parity_even(f) << 15;
  enc_pending = (w & 0x3FFF) == 0x3FFF ? f : 0;         // angle register; CLEAR ERROR returns 0
  return reply;
}
}  // namespace sim
hw_timer_t *timerBegin(uint32_t) { return (hw_timer_t *)1; }
void timerAttachInterrupt(hw_timer_t *, void (*fn)(void)) { sim::isr = fn; }
void timerAlarm(hw_timer_t *, uint64_t alarm, bool, uint64_t) { sim::period_us = alarm; sim::next_isr = sim::now_us + alarm; }

// ----------------------------------------------------------------------------- helpers
static void run_ms(double ms) {
  uint64_t end = sim::now_us + (uint64_t)(ms * 1000);
  while (sim::now_us < end) { sim::advance(25); loop(); }
}
static void can_cmd(uint8_t node, std::vector<uint8_t> d) {
  twai_message_t m = {}; m.identifier = 0x200 + node; m.data_length_code = (uint8_t)d.size();
  memcpy(m.data, d.data(), d.size()); sim::can_rx.push_back(m);
}
static void target(uint8_t node, int32_t cdeg) { std::vector<uint8_t> d(5); d[0] = jm::CMD_TARGET; memcpy(&d[1], &cdeg, 4); can_cmd(node, d); }
static jm::Status last_status(uint8_t node) {
  for (auto it = sim::can_tx.rbegin(); it != sim::can_tx.rend(); ++it)
    if (it->identifier == jm::id_status(node)) return jm::unpack_status(it->data);
  return jm::Status{};
}
static double rotor_deg() { return sim::rotor_u * 360.0 / 3200.0; }
static int fails = 0, passes = 0;
static void check(bool ok, const char *what, double val = NAN) {
  printf("  [%s] %s", ok ? "PASS" : "FAIL", what);
  if (!std::isnan(val)) printf("  (%.3f)", val);
  printf("\n");
  ok ? passes++ : fails++;
}

int main() {
  Serial.quiet = true;
  // ---- unit tests of jm_core ----
  printf("unit tests (jm_core.h)\n");
  check(jm::as5048_cmd_read(0x3FFF) == 0xFFFF, "AS5048A read-angle command frame = 0xFFFF (datasheet)");
  check(jm::as5048_cmd_read(0x0001) == 0x4001, "AS5048A clear-error command frame = 0x4001 (datasheet)");
  { uint16_t a; uint16_t f = 0x1234; f |= jm::parity_even(f) << 15; check(jm::as5048_decode(f, &a) && a == 0x1234, "decode good frame");
    check(!jm::as5048_decode(f ^ 0x0001, &a), "reject frame with bad parity"); }
  { jm::Unwrap u; u.update(16000); int64_t p = u.update(200); check(p == 16384 + 200, "unwrap forward over 0", (double)p);
    p = u.update(16300); check(p == 16300, "unwrap backward over 0", (double)p); }
  { jm::Status s{-123456, -2000, 0x5A, 17}; uint8_t b[8]; jm::pack_status(s, b); jm::Status r = jm::unpack_status(b);
    check(r.pos_cdeg == s.pos_cdeg && r.vel_ddeg_s == s.vel_ddeg_s && r.flags == s.flags && r.follow_err_ddeg == 17, "status pack/unpack"); }
  { jm::Profile p; p.vmax = 3200; p.amax = 16000; float vmaxs = 0, amaxs = 0, lastv = 0, over = 0;
    for (int i = 0; i < 3000; i++) { float v = p.step(1600, 0.001f); vmaxs = fmaxf(vmaxs, fabsf(v)); amaxs = fmaxf(amaxs, fabsf(v - lastv) / 0.001f); lastv = v; over = fmaxf(over, p.pos - 1600); }
    check(fabsf(p.pos - 1600) < 1e-3f && p.vel == 0, "profile ends exactly on target", p.pos);
    check(vmaxs <= 3200.5f, "profile respects vmax", vmaxs);
    check(amaxs <= 16000 * 1.01f, "profile respects amax", amaxs);
    check(over <= 0.5f, "profile no overshoot", over); }

  // ---- firmware in the loop ----
  printf("\nfirmware-in-the-loop (src/main.cpp on a simulated board)\n");
  sim::enc_dir = -1;                     // encoder mounted 'backwards': calibration must find it
  sim::rotor_u = 123.4;                  // arbitrary start angle
  setup();
  run_ms(50);
  check(sim::pin_level[PIN_TMC_EN] == HIGH, "driver disabled after boot (ENN high)");
  check(last_status(1).flags == 0, "status frames on 0x181, no faults at boot");
  can_cmd(1, {jm::CMD_ENABLE, 1});
  run_ms(400);
  check(sim::nvs["esign"] == -1, "first ENABLE runs calibration and learns encoder direction -1", (double)sim::nvs["esign"]);
  check(last_status(1).flags & jm::F_ENABLED, "joint enabled after calibration");
  can_cmd(1, {jm::CMD_ZERO});
  run_ms(20);
  double start = rotor_deg();
  target(1, 9000);                       // +90.00 deg
  run_ms(1500);
  jm::Status s = last_status(1);
  check(fabs(s.pos_cdeg / 100.0 - 90.0) < 0.25, "move to +90 deg: reported position", s.pos_cdeg / 100.0);
  check(fabs((rotor_deg() - start) - 90.0) < 0.25, "move to +90 deg: real rotor moved", rotor_deg() - start);
  check(!(s.flags & jm::F_MOVING) && !(s.flags & 0xFC), "standstill, no faults", s.flags);

  // missed steps in the middle of a move: rotor slips back 6 full steps
  target(1, -4500);
  run_ms(150);
  sim::rotor_u += 96;                     // slip
  run_ms(1500);
  s = last_status(1);
  check(fabs(s.pos_cdeg / 100.0 + 45.0) < 0.25, "6 lost full steps during a move are recovered (closed loop)", s.pos_cdeg / 100.0);
  check(!(s.flags & jm::F_FOLLOW_ERR), "no fault after a single slip");

  // STOP mid-move
  target(1, 36000);
  run_ms(200);
  can_cmd(1, {jm::CMD_STOP});
  run_ms(800);
  s = last_status(1);
  check(!(s.flags & jm::F_MOVING) && s.pos_cdeg < 36000 - 1000, "STOP decelerates and halts before the target", s.pos_cdeg / 100.0);

  // gear ratio 20:1 -> 90 deg output = 5 motor revolutions
  { std::vector<uint8_t> d = {jm::CMD_GEAR, 0, 0, 0}; uint16_t g = 2000; memcpy(&d[1], &g, 2); can_cmd(1, d); }
  run_ms(10);
  can_cmd(1, {jm::CMD_ZERO}); run_ms(10);
  double r0 = sim::rotor_u;
  target(1, 9000);
  run_ms(4000);
  s = last_status(1);
  check(fabs((sim::rotor_u - r0) / 3200.0 - 5.0) < 0.01, "gear 20:1: 90 deg output = 5.00 motor turns", (sim::rotor_u - r0) / 3200.0);
  check(fabs(s.pos_cdeg / 100.0 - 90.0) < 0.05, "gear 20:1: reported output angle", s.pos_cdeg / 100.0);

  // over-temperature pre-warning -> 20 % derating
  sim::drv_status = 0x01; run_ms(300);
  check(sim::drv_ma == DEF_RUN_MA * 8 / 10, "TMC2209 otpw (120 C) -> current derated 20 %", sim::drv_ma);
  sim::drv_status = 0; run_ms(300);
  check(sim::drv_ma == DEF_RUN_MA, "otpw cleared -> current restored", sim::drv_ma);

  // stall: rotor blocked during a move -> following-error fault, driver off
  target(1, 0);
  run_ms(100);
  sim::stalled = true;
  run_ms(700);
  s = last_status(1);
  check(s.flags & jm::F_FOLLOW_ERR, "blocked joint -> following-error fault", s.flags);
  check(sim::pin_level[PIN_TMC_EN] == HIGH, "driver switched off after the stall");
  sim::stalled = false;
  can_cmd(1, {jm::CMD_CLEAR_FAULT}); can_cmd(1, {jm::CMD_ENABLE, 1}); run_ms(50);
  check(last_status(1).flags & jm::F_ENABLED, "CLEAR_FAULT + ENABLE recovers");

  // supply brown-out
  sim::vm_mv = 8000; run_ms(800);
  s = last_status(1);
  check((s.flags & jm::F_VM_LOW) && !(s.flags & jm::F_ENABLED), "VM 8 V -> VM_LOW fault, driver disabled", s.flags);
  sim::vm_mv = 24000; run_ms(800);
  check(!(last_status(1).flags & jm::F_VM_LOW), "VM back to 24 V -> flag clears (stays disabled until ENABLE)");

  // node id change + broadcast disable
  can_cmd(1, {jm::CMD_SET_ID, 5}); run_ms(150);
  check(last_status(5).flags != 0xFF && sim::nvs["node"] == 5, "SET_ID 5 -> status now on 0x185, stored in flash");
  can_cmd(5, {jm::CMD_ENABLE, 1}); run_ms(50);
  can_cmd(0, {jm::CMD_ENABLE, 0}); run_ms(150);
  check(!(last_status(5).flags & jm::F_ENABLED), "broadcast (node 0) DISABLE reaches every node");

  printf("\n%d passed, %d failed\n", passes, fails);
  return fails ? 1 : 0;
}
