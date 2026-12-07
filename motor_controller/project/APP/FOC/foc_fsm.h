#ifndef __FOC_FSM_H__
#define __FOC_FSM_H__

#include "datatypes.h"

void foc_fsm_init(motor_handle_t *m);
/* Pure request setter: does not execute exit/entry, PWM or identification. */
void foc_fsm_next_state(motor_handle_t *m, fsm_state_t next_state);
/* Control ISR only, once per sampled tick. Never call from foreground commands. */
void foc_fsm_loop(motor_handle_t *m, bool outer_tick, uint32_t loop_start_ticks);

/* Freeze algorithm results after the power stage is off. */
void foc_fsm_on_disarm(motor_handle_t *m);

fsm_state_t foc_fsm_get_state(const motor_handle_t *m);

/* Foreground enable: validate, wake with IRQs enabled, commit ISR permission. */
error_t foc_fsm_request_running(motor_handle_t *m);

/** 是否处于标定执行状态；不表示是否仍保留待交付的完成通知。 */
bool foc_fsm_is_calibrating(fsm_state_t state);

/** 故障锁存后由 foc_fault 调用：关断功率级并进入 STATE_FAULT（幂等）。 */
void foc_on_fault_latched(motor_handle_t *m);

#endif /* __FOC_FSM_H__ */
