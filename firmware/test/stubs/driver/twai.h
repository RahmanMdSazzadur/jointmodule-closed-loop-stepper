#pragma once
#include <stdint.h>
#include <deque>
typedef int gpio_num_t;
typedef enum { TWAI_MODE_NORMAL } twai_mode_t;
typedef enum { TWAI_STATE_STOPPED, TWAI_STATE_RUNNING, TWAI_STATE_BUS_OFF, TWAI_STATE_RECOVERING } twai_state_t;
typedef struct { int tx, rx, mode; int rx_queue_len, tx_queue_len; } twai_general_config_t;
typedef struct { int brp; } twai_timing_config_t;
typedef struct { uint32_t code; } twai_filter_config_t;
typedef struct { twai_state_t state; } twai_status_info_t;
typedef struct {
  union { struct { uint32_t extd : 1; uint32_t rtr : 1; uint32_t ss : 1; uint32_t self : 1; uint32_t dlc_non_comp : 1; uint32_t reserved : 27; }; uint32_t flags; };
  uint32_t identifier; uint8_t data_length_code; uint8_t data[8];
} twai_message_t;
#define TWAI_GENERAL_CONFIG_DEFAULT(tx, rx, m) twai_general_config_t{(int)(tx), (int)(rx), (int)(m), 5, 5}
#define TWAI_TIMING_CONFIG_500KBITS() twai_timing_config_t{8}
#define TWAI_FILTER_CONFIG_ACCEPT_ALL() twai_filter_config_t{0}
namespace sim { extern std::deque<twai_message_t> can_rx, can_tx; }
inline int twai_driver_install(const twai_general_config_t *, const twai_timing_config_t *, const twai_filter_config_t *) { return 0; }
inline int twai_start() { return 0; }
inline int twai_initiate_recovery() { return 0; }
inline int twai_transmit(const twai_message_t *m, int) { sim::can_tx.push_back(*m); return 0; }
inline int twai_receive(twai_message_t *m, int) { if (sim::can_rx.empty()) return -1; *m = sim::can_rx.front(); sim::can_rx.pop_front(); return 0; }
inline int twai_get_status_info(twai_status_info_t *s) { s->state = TWAI_STATE_RUNNING; return 0; }
