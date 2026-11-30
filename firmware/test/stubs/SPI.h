#pragma once
#include <stdint.h>
#define FSPI 2
#define MSBFIRST 1
#define SPI_MODE1 1
struct SPISettings { SPISettings(uint32_t, int, int) {} };
namespace sim { uint16_t enc_transfer(uint16_t w); }
class SPIClass {
 public:
  SPIClass(int) {}
  void begin(int, int, int, int) {}
  void beginTransaction(SPISettings) {}
  void endTransaction() {}
  uint16_t transfer16(uint16_t w) { return sim::enc_transfer(w); }
};
