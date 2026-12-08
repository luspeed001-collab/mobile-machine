#ifndef BSP_CAN_PROBE_H
#define BSP_CAN_PROBE_H
#include "stm32h7xx_hal.h"
#define FDCANx_IT0_IRQHandler FDCAN2_IT0_IRQHandler
typedef struct {
    uint32_t init_error, loop_ms, tx_queued, tx_completed, tx_failed;
    uint32_t rx_frames, status_replies, last_reply_ms, online;
    uint32_t statusword, abort_code, last_rx_id, unexpected_reply;
    uint32_t bus_off, error_passive, last_error, tx_error_count, rx_error_count;
    uint32_t can_clock_hz, bitrate;
    uint32_t firmware_version;
    uint32_t digital_inputs, input_replies, input_last_ms;
    uint32_t input_xor, input_changes, home_active, positive_limit_active;
    uint32_t si_config[6], config_valid_mask, config_abort_mask;
    uint32_t abort_index, sdo_timeouts;
    /* 1010 subindices 0..4; valid and abort masks distinguish unread from zero. */
    uint32_t store_capability[5], store_valid_mask, store_abort_mask;
    uint32_t store_abort_code[5], store_timeout_mask;
    uint32_t si_size[6];
    uint8_t last_rx_data[8];
} ProbeStatus;
extern volatile ProbeStatus g_probe;
extern FDCAN_HandleTypeDef hFDCan;

void MX_CAN_Init(void);
void Probe_Poll(void);
#endif
