#pragma once
#include <map>
#include <string>
#include <stdint.h>
namespace sim { extern std::map<std::string, long long> nvs; }
class Preferences {
  long long g(const char *k, long long d) { auto it = sim::nvs.find(k); return it == sim::nvs.end() ? d : it->second; }
 public:
  bool begin(const char *, bool) { return true; }
  void end() {}
  uint8_t getUChar(const char *k, uint8_t d) { return (uint8_t)g(k, d); }
  int8_t getChar(const char *k, int8_t d) { return (int8_t)g(k, d); }
  uint16_t getUShort(const char *k, uint16_t d) { return (uint16_t)g(k, d); }
  uint32_t getULong(const char *k, uint32_t d) { return (uint32_t)g(k, d); }
  int32_t getLong(const char *k, int32_t d) { return (int32_t)g(k, d); }
  void putUChar(const char *k, uint8_t v) { sim::nvs[k] = v; }
  void putChar(const char *k, int8_t v) { sim::nvs[k] = v; }
  void putUShort(const char *k, uint16_t v) { sim::nvs[k] = v; }
  void putULong(const char *k, uint32_t v) { sim::nvs[k] = v; }
  void putLong(const char *k, int32_t v) { sim::nvs[k] = v; }
};
