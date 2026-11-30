#pragma once
#include <stdint.h>
#define GPIO_OUT_W1TS_REG 1
#define GPIO_OUT_W1TC_REG 2
namespace sim { void reg_write(int reg, uint32_t mask); }
#define REG_WRITE(r, v) sim::reg_write((r), (v))
