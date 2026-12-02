#ifndef __FOC_FSM_H__
#define __FOC_FSM_H__

#include "datatypes.h"
#include "foc_calibration.h"
#include "identification/ident_engine.h"

void foc_fsm_init(motor_handle_t *m);
/* Pure request setter: does not execute exit/entry, PWM or identification. */
void foc_fsm_next_state(motor_handle_t *m, fsm_state_t next_state);
/* Control ISR only, once per sampled tick. Never call from foreground commands. */
void foc_fsm_loop(motor_handle_t *m, bool outer_tick, uint32_t loop_start_ticks);

/* Foreground commissioning commands; ISR execution belongs to calibration states. */
error_t foc_fsm_start_identification(motor_handle_t *m, ident_mode_t mode, const ident_config_t *cfg);
void foc_fsm_stop_identification(motor_handle_t *m);
error_t foc_fsm_start_alignment(motor_handle_t *m, cal_elec_align_method_t method);

error_t foc_fsm_start_verification(motor_handle_t *m);

fsm_state_t foc_fsm_get_state(const motor_handle_t *m);

/* Foreground enable: validate, wake with IRQs enabled, commit ISR permission. */
error_t foc_fsm_request_running(motor_handle_t *m);

/** 前台请求；Rs/Ls、磁链先准备辨识后进入对应状态，禁止从 ISR 调用。 */
void foc_fsm_request_calibration(motor_handle_t *m, fsm_state_t entry_state);

/** 是否处于标定 FSM 段 */
bool foc_fsm_is_calibrating(fsm_state_t state);

/** 故障锁存后由 foc_fault 调用：关断功率级并进入 STATE_FAULT（幂等）。 */
void foc_on_fault_latched(motor_handle_t *m);

#endif /* __FOC_FSM_H__ */
