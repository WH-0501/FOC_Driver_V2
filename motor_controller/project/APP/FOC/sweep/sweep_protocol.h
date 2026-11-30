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
static inline uint32_t sweep_protocol_report_interval(uint32_t interval, bool recording)
{
  /* Preserve disabled telemetry (0); retain 20 Hz supervision while recording. */
  return recording && interval && interval < 50000u ? 50000u : interval;
}
#endif
