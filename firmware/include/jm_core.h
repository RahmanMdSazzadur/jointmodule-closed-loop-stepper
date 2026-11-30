// jm_core.h - platform-independent logic of the joint module firmware (unit-tested on the host).
// AS5048A frame helpers, multi-turn unwrap, CAN protocol packing, trapezoidal motion profile.
#pragma once
#include <stdint.h>
#include <string.h>
#include <math.h>

namespace jm {

// ----------------------------------------------------------------------------- AS5048A
// 16-bit frames, bit15 = even parity over bits 0..15, bit14 = R/W (command) or error flag (response).
inline uint16_t parity_even(uint16_t v) {          // returns 1 if v (15 LSBs) has an odd number of ones
  v &= 0x7FFF;
  v ^= v >> 8; v ^= v >> 4; v ^= v >> 2; v ^= v >> 1;
  return v & 1;
}
inline uint16_t as5048_cmd_read(uint16_t addr) {
  uint16_t f = 0x4000 | (addr & 0x3FFF);            // read bit set
  return f | (parity_even(f) << 15);
}
// result: true if parity ok and error flag clear; angle14 = 0..16383
inline bool as5048_decode(uint16_t frame, uint16_t *angle14) {
  if (((frame >> 15) & 1) != parity_even(frame)) return false;
  if (frame & 0x4000) return false;                 // error flag (needs CLEAR ERROR read)
  *angle14 = frame & 0x3FFF;
  return true;
}
static const uint16_t AS5048_REG_ANGLE = 0x3FFF;
static const uint16_t AS5048_REG_DIAG  = 0x3FFD;    // AGC + magnet field flags
static const uint16_t AS5048_REG_CLRERR = 0x0001;

// multi-turn accumulation of a 14-bit absolute angle
struct Unwrap {
  int32_t turns = 0;
  int32_t last = -1;
  int64_t update(uint16_t a14) {                    // returns absolute position in counts (16384 / rev)
    int32_t a = a14;
    if (last >= 0) {
      int32_t d = a - last;
      if (d > 8192) turns--;
      else if (d < -8192) turns++;
    }
    last = a;
    return (int64_t)turns * 16384 + a;
  }
};

// ----------------------------------------------------------------------------- CAN protocol
// Standard 11-bit IDs.  node = 1..63
//   master -> node : 0x200 + node   byte0 = command, bytes 1..7 payload (little-endian)
//   node -> master : 0x180 + node   status (100 Hz while enabled, 10 Hz idle, or on GET_STATUS)
//   node -> master : 0x280 + node   telemetry (10 Hz): VM mV, run current mA, driver status bits
//   broadcast      : 0x200 (node 0) = command to every node (e.g. emergency STOP / DISABLE)
enum Cmd : uint8_t {
  CMD_ENABLE = 0x01,      // u8 1/0
  CMD_TARGET = 0x02,      // i32 target, 0.01 deg of output shaft
  CMD_VMAX = 0x03,        // u32 0.01 deg/s
  CMD_AMAX = 0x04,        // u32 0.01 deg/s^2
  CMD_CURRENT = 0x05,     // u16 run mA, u8 hold %
  CMD_ZERO = 0x06,        // set present position = 0
  CMD_STOP = 0x07,        // decelerate to standstill (keeps enabled)
  CMD_GET_STATUS = 0x08,
  CMD_SET_ID = 0x09,      // u8 new node id (stored in flash)
  CMD_CLEAR_FAULT = 0x0A,
  CMD_GEAR = 0x0B,        // u16 gear ratio x100 (motor turns per output turn), u8 direction invert
  CMD_HEARTBEAT = 0x0C,   // u16 timeout ms (0 = off): no command for that long -> disable
};
enum Flag : uint8_t {
  F_ENABLED = 1 << 0, F_MOVING = 1 << 1, F_FOLLOW_ERR = 1 << 2, F_ENC_ERR = 1 << 3,
  F_DRV_OTPW = 1 << 4, F_DRV_FAULT = 1 << 5, F_VM_LOW = 1 << 6, F_TIMEOUT = 1 << 7,
};
inline uint16_t id_cmd(uint8_t node) { return 0x200 + node; }
inline uint16_t id_status(uint8_t node) { return 0x180 + node; }
inline uint16_t id_telem(uint8_t node) { return 0x280 + node; }

inline void put_i32(uint8_t *p, int32_t v) { memcpy(p, &v, 4); }   // ESP32-C3 and x86 are little-endian
inline void put_u32(uint8_t *p, uint32_t v) { memcpy(p, &v, 4); }
inline void put_u16(uint8_t *p, uint16_t v) { memcpy(p, &v, 2); }
inline void put_i16(uint8_t *p, int16_t v) { memcpy(p, &v, 2); }
inline int32_t get_i32(const uint8_t *p) { int32_t v; memcpy(&v, p, 4); return v; }
inline uint32_t get_u32(const uint8_t *p) { uint32_t v; memcpy(&v, p, 4); return v; }
inline uint16_t get_u16(const uint8_t *p) { uint16_t v; memcpy(&v, p, 2); return v; }

struct Status { int32_t pos_cdeg; int16_t vel_ddeg_s; uint8_t flags; uint8_t follow_err_ddeg; };
inline uint8_t pack_status(const Status &s, uint8_t out[8]) {
  put_i32(out, s.pos_cdeg); put_i16(out + 4, s.vel_ddeg_s); out[6] = s.flags; out[7] = s.follow_err_ddeg;
  return 8;
}
inline Status unpack_status(const uint8_t in[8]) {
  Status s; s.pos_cdeg = get_i32(in); memcpy(&s.vel_ddeg_s, in + 4, 2); s.flags = in[6]; s.follow_err_ddeg = in[7];
  return s;
}

// ----------------------------------------------------------------------------- motion profile
// Trapezoidal profile in microsteps, evaluated at a fixed rate (dt).  Produces a velocity command
// (microsteps/s) for the step generator.  Stops exactly at the target (no overshoot).
struct Profile {
  float pos = 0;        // planned position, microsteps
  float vel = 0;        // microsteps/s
  float vmax = 3200;    // microsteps/s
  float amax = 16000;   // microsteps/s^2
  float step(float target, float dt) {
    float err = target - pos;
    float dir = err > 0 ? 1.f : -1.f;
    float dist = fabsf(err);
    float dv = amax * dt;
    // fastest speed from which a discrete-time (pos += v*dt after the v update) decel still stops on target
    float vstop = dv * (sqrtf(0.25f + 2.f * dist / (dv * dt)) - 0.5f);
    float vdes = dir * fminf(vmax, vstop);
    if (vel < vdes) vel = fminf(vel + dv, vdes);
    else vel = fmaxf(vel - dv, vdes);
    if (fabsf(vel) * dt >= dist && fabsf(vel) <= dv * 1.0001f) {   // final step lands on the target
      vel = 0; pos = target; return 0;
    }
    pos += vel * dt;
    return vel;
  }
};

}  // namespace jm
