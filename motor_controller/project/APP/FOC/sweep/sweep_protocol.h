#ifndef FOC_SWEEP_PROTOCOL_H
#define FOC_SWEEP_PROTOCOL_H
#include "foc_sweep.h"
#define SWEEP_CMD_CONTROL 0xBCu
#define SWEEP_CMD_STATUS  0xBDu
#define SWEEP_CMD_RESULT  0xBEu
/* Foreground only, validated unicast requests; callback retains existing TX queue. */
bool sweep_protocol_handle(motor_handle_t *m, uint8_t cmd, const uint8_t *payload,
                           uint8_t length, void (*reply)(uint8_t, const uint8_t *, uint8_t));
/* Foreground transport hooks. Keep feature gates and bulk-send budget here,
 * not in the generic CAN scheduler. Call poll only after pending replies. */
#if FOC_SWEEP_ENABLED
bool sweep_protocol_recording(const motor_handle_t *m);
void sweep_protocol_poll(uint32_t node,
    bool (*send)(uint32_t, uint8_t, const uint8_t *, uint8_t));
#else
static inline bool sweep_protocol_recording(const motor_handle_t *m) { (void)m; return false; }
static inline void sweep_protocol_poll(uint32_t node,
    bool (*send)(uint32_t, uint8_t, const uint8_t *, uint8_t)) { (void)node; (void)send; }
#endif
/**
 * @brief 上报周期计算函数. 用于计算上报周期. 最小上报周期为 50ms
 * 
 * 1. 如果未使能 sweep，则返回 interval
 * 2. 如果使能 sweep
 *   2.1. 如果上报周期为 0，则返回 0
 *   2.2. 如果上报周期小于 50ms，则返回 50ms
 *   2.3. 如果上报周期大于 50ms，则返回上报周期
 */
static inline uint32_t sweep_protocol_report_interval(uint32_t interval, bool recording)
{
  /* Preserve disabled telemetry (0); retain 20 Hz supervision while recording. */
  return recording && interval && interval < 50000u ? 50000u : interval;
}
#endif
