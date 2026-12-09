#ifndef FOC_IDENTIFICATION_H
#define FOC_IDENTIFICATION_H
#include "ident_engine.h"
#include "datatypes.h"
typedef struct {
  ident_stage_t stage;
  ident_error_t error;
  error_t completion_error; /* Frozen at hardware-off, not inferred from later fault state. */
  ident_result_t result;
  ident_diagnostic_t diagnostic;
  uint32_t elapsed_ms;
} foc_ident_status_t;
void foc_ident_defaults(motor_handle_t *m, ident_config_t *cfg);
/* Foreground MC calls prepare and begin in short IRQ critical sections.
 * prepare publishes MOTOR_CAL_IDENT and leaves ready false; begin sets ready
 * after the driver wakes. Neither call changes m->fsm. Disarm clears cal_job. */
error_t foc_ident_prepare(motor_handle_t *m, ident_mode_t mode, const ident_config_t *cfg,
                         bool use_existing_alignment);
bool foc_ident_begin(motor_handle_t *m);
/* Sole context-release hook: called by motor_disarm/shutdown, no FSM/PWM calls.
 * Clears motor_runtime_t.cal_job after the power stage is off. */
void foc_ident_on_disarm(motor_handle_t *m);
bool foc_ident_active(const motor_handle_t *m);
/* One ISR tick. Returns true while the job is prepared or running.
 * On false, the FSM handles completion and hardware disarm. */
bool foc_ident_run_isr(motor_handle_t *m);
void foc_ident_status(foc_ident_status_t *status);
error_t foc_ident_apply(motor_handle_t *m);
#endif
