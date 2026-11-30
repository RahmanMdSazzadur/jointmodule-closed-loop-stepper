#pragma once
#include <stdint.h>
class Stream {};
class HardwareSerial;
namespace sim { extern uint32_t drv_status; extern uint16_t drv_ma; }
class TMC2209Stepper {
 public:
  TMC2209Stepper(HardwareSerial *, float, uint8_t) {}
  void begin() {}
  uint8_t test_connection() { return 0; }
  void pdn_disable(bool) {} void mstep_reg_select(bool) {} void I_scale_analog(bool) {} void internal_Rsense(bool) {}
  void toff(uint8_t) {} void blank_time(uint8_t) {} void microsteps(uint16_t) {} void intpol(bool) {} void dedge(bool) {}
  void en_spreadCycle(bool) {} void pwm_autoscale(bool) {} void pwm_autograd(bool) {} void TPOWERDOWN(uint8_t) {}
  void iholddelay(uint8_t) {}
  void rms_current(uint16_t ma, float) { sim::drv_ma = ma; }
  uint16_t rms_current() { return sim::drv_ma; }
  uint32_t DRV_STATUS() { return sim::drv_status; }
  uint32_t IOIN() { return 0x21000000; }
};
