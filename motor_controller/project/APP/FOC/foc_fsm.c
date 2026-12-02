#include <stdio.h>
#include "foc_fsm.h"
#include "foc.h"
#include "control_mode.h"
#include "motor.h"
#include "mc_interface.h"
#include "foc_fault.h"
#include "foc_pid.h"
#include "board.h"
#include "identification/foc_identification.h"

#ifndef FOC_DEFAULT_CTRL_MODE
#define FOC_DEFAULT_CTRL_MODE CTRL_MODE_SPEED_OPEN_LOOP
#endif

static bool is_identification(fsm_state_t state)
{
  return state == STATE_RSLS_CALIBRATION || state == STATE_FLUX_CALIBRATION;
}

static void foc_fsm_on_exit(motor_handle_t *m, fsm_state_t state, fsm_state_t next)
{
  if (state == STATE_RUNNING && next != STATE_RUNNING && next != STATE_IDLE &&
      motor_runtime(m)->run_enable != MOTOR_RUN_OFF)
    motor_disarm(m);
  /* Rs/Ls -> flux keeps the context. IDLE's own entry disarms once. Other
   * exits must release a still-active measurement before entering the target. */
  if (state == STATE_ELECTRICAL_ALIGNMENT && next != state && next != STATE_IDLE &&
      cal_alignment_active(m)) motor_disarm(m);
  if (is_identification(state) && !is_identification(next) &&
      next != STATE_IDLE && foc_ident_active(m)) motor_disarm(m);
}

static void foc_fsm_on_enter(motor_handle_t *m, fsm_state_t state)
{
  motor_runtime_t *rt;

  if (m == NULL)
  {
    return;
  }

  rt = motor_runtime(m);
  if (rt == NULL)
  {
    return;
  }

  switch (state)
  {
    case STATE_IDLE:
      motor_disarm(m);
      break;
    case STATE_ENCODER_CALIBRATION:
    case STATE_ANTICOGGING:
      /* Unsupported calibration must never chain into rotation. */
      foc_fsm_next_state(m, STATE_IDLE);
      break;
    case STATE_ELECTRICAL_ALIGNMENT:
      break; /* A prepared job owns the stage; manual requests may repeat. */
    case STATE_RUNNING:
      (void)foc_pid_clear(&m->id_pid);
      (void)foc_pid_clear(&m->iq_pid);
      rt->open_loop_elec_angle_rad = m->state.theta_elec_rad;
      rt->open_loop_omega = 0.0f;
      rt->open_loop_uq = 0.0f;
      rt->open_loop_iq = 0.0f;
      break;
    case STATE_FAULT:
      break;
    default:
      break;
  }
}

static void foc_fsm_on_run(motor_handle_t *m, fsm_state_t state, bool outer_tick, uint32_t loop_start_ticks)
{
  if (m == NULL) return;

  switch (state)
  {
    case STATE_IDLE:
      /* 等待 mc_enable / foc_fsm_request_running 显式请求，不自动进入标定链 */
      break;
    case STATE_RSLS_CALIBRATION:
    case STATE_FLUX_CALIBRATION:
    {
      ident_stage_t stage = foc_ident_run_isr(m);
      if (motor_fault_is_latched(m))
      {
        foc_on_fault_latched(m);
      }
      else if (stage == IDENT_SPIN || stage == IDENT_FLUX_SAMPLE)
      {
        foc_fsm_next_state(m, STATE_FLUX_CALIBRATION);
      }
      else if (stage < IDENT_RS_LOW || stage > IDENT_LQ)
      {
        /* Completed, cancelled, failed, or entered without a prepared job. */
        /* External disarm may already have released this job. */
        if (foc_ident_active(m) || motor_is_armed(m)) motor_disarm(m);
        foc_fsm_next_state(m, STATE_IDLE);
      }
      break;
    }
    case STATE_ELECTRICAL_ALIGNMENT:
    {
      bool running = cal_alignment_step(m);
      if (motor_fault_is_latched(m)) foc_on_fault_latched(m);
      else if (!running) {
        if (cal_alignment_active(m) || motor_is_armed(m)) motor_disarm(m);
        foc_fsm_next_state(m, STATE_IDLE);
      }
      break;
    }
    case STATE_ENCODER_CALIBRATION:
    case STATE_ANTICOGGING:
      break;
    case STATE_RUNNING:
      if (motor_fault_is_latched(m) || (m->fsm == STATE_FAULT))
      {
        foc_on_fault_latched(m);
        break;
      }
      if (!control_mode_needs_pwm(m->ctrl_mode))
      {
        motor_disarm(m);
        if (m->ctrl_mode == CTRL_MODE_IDLE) { foc_fsm_next_state(m, STATE_IDLE); }
        else
        {
          motor_fault_raise(m, FAULT_PARAM);
          foc_fsm_next_state(m, STATE_FAULT);
        }
        break;
      }
      /* Wake-up is foreground-only. A disarm revokes permission to run;
       * neither a raw RUNNING request nor this ISR may re-enable hardware. */
      if (motor_runtime(m)->run_enable == MOTOR_RUN_WAKING) break;
      if (motor_runtime(m)->run_enable != MOTOR_RUN_READY || !motor_is_armed(m))
      {
        if (motor_is_armed(m)) motor_disarm(m);
        foc_fsm_next_state(m, STATE_IDLE);
        break;
      }
      foc_run_running(m, outer_tick, loop_start_ticks);
      break;
    case STATE_FAULT:
      break;
    default:
      break;
  }
}

void foc_fsm_init(motor_handle_t *m)
{
  motor_runtime_t *rt;

  if (m == NULL)
  {
    return;
  }

  rt = motor_runtime(m);
  if (rt == NULL)
  {
    return;
  }

  rt->fsm_enter_pending = 0u;
  rt->fsm_active_state = STATE_IDLE;
  rt->run_enable = MOTOR_RUN_OFF;
  m->ctrl_mode = FOC_DEFAULT_CTRL_MODE;
  m->fsm = STATE_IDLE;
}

void foc_fsm_next_state(motor_handle_t *m, fsm_state_t next_state)
{
  /* Record the requested state only. Lifecycle work belongs to the executor. */
  motor_runtime_t *rt;
  if (m == NULL || (unsigned)next_state >= STATE_MAX || m->fsm == next_state) return;
  m->fsm = next_state;
  rt = motor_runtime(m);
  if (rt != NULL) rt->fsm_enter_pending = 1u;
}

error_t foc_fsm_start_identification(motor_handle_t *m, ident_mode_t mode,
                                     const ident_config_t *cfg)
{
  uint32_t irq;
  error_t err;
  fsm_state_t entry = mode == IDENT_FLUX ? STATE_FLUX_CALIBRATION : STATE_RSLS_CALIBRATION;
  if (m == NULL) return ERR_NULL;

  /* Publish context and state together. No PWM or waiting in this section. */
  irq = __get_PRIMASK(); __disable_irq();
  err = mc_kth71_cal_active() ? ERR_CALIBRATING : foc_ident_prepare(m, mode, cfg);
  if (err == ERR_NONE) foc_fsm_next_state(m, entry);
  __set_PRIMASK(irq);
  if (err != ERR_NONE) return err;

  /* Foreground only: gate-driver wake-up can take milliseconds. */
  m->out.duty_a = m->out.duty_b = m->out.duty_c = 0;
  motor_arm(m);

  irq = __get_PRIMASK(); __disable_irq();
  if (m->fsm != entry || !foc_ident_begin(m))
  {
    /* Wake-up may have completed after an earlier stop: always turn it off.
     * The notification also aborts/releases any remaining context. */
    motor_disarm(m);
    /* A newer request/fault always wins over this failed start. */
    if (m->fsm == entry)
      foc_fsm_next_state(m, motor_fault_is_latched(m) ? STATE_FAULT : STATE_IDLE);
    err = ERR_STATE;
  }
  __set_PRIMASK(irq);
  return err;
}

static error_t start_alignment(motor_handle_t *m, cal_elec_align_method_t method, bool verify)
{
  uint32_t irq;
  error_t err;
  if (m == NULL) return ERR_NULL;
  irq = __get_PRIMASK(); __disable_irq();
  err = mc_kth71_cal_active() ? ERR_CALIBRATING :
      (verify ? cal_verification_prepare(m) : cal_alignment_prepare(m, method));
  if (err == ERR_NONE) foc_fsm_next_state(m, STATE_ELECTRICAL_ALIGNMENT);
  __set_PRIMASK(irq);
  if (err != ERR_NONE) return err;
  m->out.duty_a = m->out.duty_b = m->out.duty_c = 0;
  motor_arm(m);
  irq = __get_PRIMASK(); __disable_irq();
  if (m->fsm != STATE_ELECTRICAL_ALIGNMENT || !cal_alignment_begin(m)) {
    motor_disarm(m);
    if (m->fsm == STATE_ELECTRICAL_ALIGNMENT)
      foc_fsm_next_state(m, motor_fault_is_latched(m) ? STATE_FAULT : STATE_IDLE);
    err = motor_fault_is_latched(m) ? ERR_FAULT_LATCHED : ERR_STATE;
  }
  __set_PRIMASK(irq);
  return err;
}

error_t foc_fsm_start_alignment(motor_handle_t *m, cal_elec_align_method_t method)
{
  return start_alignment(m, method, false);
}
error_t foc_fsm_start_verification(motor_handle_t *m)
{
  return start_alignment(m, CAL_ELEC_ALIGN_UD, true);
}

void foc_fsm_stop_identification(motor_handle_t *m)
{
  uint32_t irq;
  if (m == NULL) return;
  irq = __get_PRIMASK(); __disable_irq();
  if (foc_ident_active(m) || (is_identification(m->fsm) && motor_is_armed(m)))
    motor_disarm(m);
  if (is_identification(m->fsm))
    foc_fsm_next_state(m, motor_fault_is_latched(m) ? STATE_FAULT : STATE_IDLE);
  __set_PRIMASK(irq);
}

fsm_state_t foc_fsm_get_state(const motor_handle_t *m)
{
  if (m == NULL)
  {
    return STATE_IDLE;
  }

  return m->fsm;
}

error_t foc_fsm_request_running(motor_handle_t *m)
{
  motor_runtime_t *rt = motor_runtime(m);
  uint32_t irq;
  error_t err = ERR_NONE;
  if (m == NULL || rt == NULL) return ERR_NULL;
  irq = __get_PRIMASK(); __disable_irq();
  if (motor_fault_is_latched(m) || m->fsm == STATE_FAULT) err = ERR_FAULT_LATCHED;
  else if (!m->current_offset_cal_done) err = ERR_OFFSET_CAL;
  else if (!control_mode_needs_pwm(m->ctrl_mode)) err = ERR_CTRL_MODE;
  else if (foc_fsm_is_calibrating(m->fsm)) err = ERR_CALIBRATING;
  else if (m->fsm != STATE_IDLE || motor_is_armed(m))
  {
    err = m->fsm == STATE_RUNNING && rt->run_enable == MOTOR_RUN_READY &&
          motor_is_armed(m) ? ERR_NONE : ERR_STATE;
    __set_PRIMASK(irq);
    return err;
  }
  if (err == ERR_NONE)
  {
    rt->run_enable = MOTOR_RUN_WAKING;
    foc_fsm_next_state(m, STATE_RUNNING);
  }
  __set_PRIMASK(irq);
  if (err != ERR_NONE) return err;

  m->out.duty_a = m->out.duty_b = m->out.duty_c = 0;
  motor_arm(m); /* May wait for the driver; interrupts remain enabled. */

  irq = __get_PRIMASK(); __disable_irq();
  if (m->fsm == STATE_RUNNING && rt->run_enable == MOTOR_RUN_WAKING &&
      motor_is_armed(m) && !motor_fault_is_latched(m))
  {
    rt->outer_loop_skip = 0u; /* First committed sample also updates the outer loop. */
    rt->run_enable = MOTOR_RUN_READY;
  }
  else
  {
    motor_disarm(m); /* A cancelled wake-up may still have enabled the driver. */
    if (m->fsm == STATE_RUNNING)
      foc_fsm_next_state(m, motor_fault_is_latched(m) ? STATE_FAULT : STATE_IDLE);
    err = motor_fault_is_latched(m) ? ERR_FAULT_LATCHED : ERR_STATE;
  }
  __set_PRIMASK(irq);
  return err;
}

bool foc_fsm_is_calibrating(fsm_state_t state)
{
  return (state >= STATE_ENCODER_CALIBRATION) && (state <= STATE_ANTICOGGING);
}

void foc_fsm_request_calibration(motor_handle_t *m, fsm_state_t entry_state)
{
  if (m == NULL)
  {
    return;
  }

  /* Foreground only: prepare the algorithm and wake the driver before the
   * ISR owns the calibration state. Merely assigning the state is not enough. */
  if (entry_state == STATE_RSLS_CALIBRATION || entry_state == STATE_FLUX_CALIBRATION)
  {
    (void)foc_fsm_start_identification(m, entry_state == STATE_RSLS_CALIBRATION ? IDENT_RSLS : IDENT_FLUX, NULL);
    return;
  }

  if (entry_state == STATE_ELECTRICAL_ALIGNMENT) {
    (void)foc_fsm_start_alignment(m, CAL_ELEC_ALIGN_METHOD_DEFAULT);
    return;
  }

  if (m->fsm != STATE_IDLE)
  {
    return;
  }

  if (motor_fault_is_latched(m) || !m->current_offset_cal_done)
  {
    return;
  }

  if (!foc_fsm_is_calibrating(entry_state))
  {
    return;
  }

  foc_fsm_next_state(m, entry_state);
}

/**
 * @brief 故障锁定：停机并进入故障状态
 * 
 * 1. 停机
 * 2. 进入故障状态
 * 
 * @param m: 电机句柄
 */
void foc_on_fault_latched(motor_handle_t *m)
{
  if (m == NULL)
  {
    return;
  }

  if (m->fsm == STATE_FAULT)
  {
    return;
  }

  motor_shutdown(m);
  foc_fsm_next_state(m, STATE_FAULT);
}

void foc_fsm_loop(motor_handle_t *m, bool outer_tick, uint32_t loop_start_ticks)
{
  motor_runtime_t *rt;

  if (m == NULL)
  {
    return;
  }

  rt = motor_runtime(m);
  if (rt == NULL)
  {
    return;
  }

  while (rt->fsm_enter_pending)
  {
    fsm_state_t next = m->fsm;
    rt->fsm_enter_pending = 0u;
    foc_fsm_on_exit(m, (fsm_state_t)rt->fsm_active_state, next);
    rt->fsm_active_state = (uint8_t)next;
    foc_fsm_on_enter(m, next);
  }

  foc_fsm_on_run(m, m->fsm, outer_tick, loop_start_ticks);
}
