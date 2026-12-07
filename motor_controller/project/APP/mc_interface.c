#include "mc_interface.h"
#include "foc.h"
#include "foc_calibration.h"
#include "identification/foc_identification.h"
#include "foc_fsm.h"
#include "foc_fault.h"
#include "foc_pid.h"
#include "foc_sense.h"
#include "board.h"
#include "motor.h"
#include "control_mode.h"
#include "error_types.h"
#include "encoder/kth71xx.h"
#include "dwt_profile_delay.h"

#ifndef MC_KTH71_CAL_STATUS_POLL_MS
#define MC_KTH71_CAL_STATUS_POLL_MS (500u)
#endif

typedef enum
{
  MC_KTH71_CAL_PHASE_IDLE = 0,
  MC_KTH71_CAL_PHASE_SPINUP,
  MC_KTH71_CAL_PHASE_ANLC,
} mc_kth71_cal_phase_t;

static struct
{
  mc_kth71_cal_phase_t phase;
  uint8_t anlc_status;
  uint8_t anlc_status_valid;
  uint32_t last_anlc_poll_us;
} s_kth71_cal = {
  .phase = MC_KTH71_CAL_PHASE_IDLE,
  .anlc_status = KTH71_ANLC_STATUS_IDLE,
  .anlc_status_valid = 1u,
  .last_anlc_poll_us = 0u,
};

static void mc_kth71_cal_reset(void)
{
  s_kth71_cal.phase = MC_KTH71_CAL_PHASE_IDLE;
  s_kth71_cal.anlc_status = KTH71_ANLC_STATUS_IDLE;
  s_kth71_cal.anlc_status_valid = 1u;
  s_kth71_cal.last_anlc_poll_us = 0u;
}

static error_t mc_platform_init(void)
{
  board_init();
  return ERR_NONE;
}

static error_t mc_runtime_start(void)
{
  board_register_current_loop_callback(mc_current_loop_isr);
  if (current_hw_init() != ERR_NONE)
  {
    return ERR_SENSOR;
  }
  return ERR_NONE;
}

static bool s_auto_align_pending;

/* Foreground only. A receiver reserves the algorithm result until it accepts it. */
static struct
{
  mc_calibration_notify_fn notify;
  uint16_t tag;
  uint8_t type;
} s_calibration_reply;

error_t mc_init(void)
{
  error_t ret;
  motor_handle_t *m;
  motor_config_t cfg;

  /*
   * 必须先载入独立 cfg，再 foc_init 拷贝进 m->config。
   * 不可 motor_config_init(&m->config) 后调 foc_init(m,&m->config)：
   * foc_init 开头 memset(m,0) 会清零刚载入的 config，且 *config 读到的也是全 0。
   */
  (void)motor_config_init(&cfg);
  // motor_config_reset(&cfg); // for test

  ret = mc_platform_init();
  if (ret != ERR_NONE)
  {
    return ret;
  }

  if (motor_hw_init() != ERR_NONE)
  {
    return ERR_FAIL;
  }

  m = motor_get_handler();
  foc_init(m, &cfg);
  if (!m->current_offset_cal_done)
  {
    motor_disarm(m);
    return ERR_OFFSET_CAL;
  }

  s_calibration_reply.notify = NULL;
  s_auto_align_pending = m->config.auto_align_electrical;
  ret = mc_runtime_start();
  if (ret != ERR_NONE)
  {
    return ret;
  }

  return ERR_NONE;
}

static void mc_deliver_calibration_result(motor_handle_t *m)
{
  mc_calibration_event_t event;

  if (!s_calibration_reply.notify) return;
  event.type = (mc_calibration_type_t)s_calibration_reply.type;
  event.sample = false;

  switch (event.type)
  {
    case MC_CAL_ELECTRICAL_ALIGN:
      if (!cal_alignment_result(&event.data.alignment)) return;
      break;
    case MC_CAL_ELECTRICAL_VERIFY:
      if (cal_verification_sample(&event.data.sample, false))
      {
        event.sample = true;
        if (s_calibration_reply.notify(&event, s_calibration_reply.tag))
          (void)cal_verification_sample(NULL, true);
        return;
      }
      if (!cal_verification_result(&event.data.verification)) return;
      break;
    default:
      /* The ISR releases the context after disarm. New starts are foreground
       * only and are blocked until this receiver accepts the result. */
      if (foc_ident_active(m)) return;
      foc_ident_status(&event.data.identification);
      break;
  }

  if (s_calibration_reply.notify(&event, s_calibration_reply.tag))
    s_calibration_reply.notify = NULL;
}

void mc_poll(void)
{
  motor_handle_t *m = motor_get_handler();

  foc_sense_poll_vbus(m);
  mc_kth71_cal_service();
  motor_fault_protect(m);
  mc_deliver_calibration_result(m);
  if (s_auto_align_pending) {
    s_auto_align_pending = false;
    if (m->fsm == STATE_IDLE && !motor_is_armed(m))
      (void)mc_start_electrical_alignment(CAL_ELEC_ALIGN_METHOD_DEFAULT);
  }
}

void mc_current_loop_isr(void)
{
  foc_control_loop(motor_get_handler());
}

error_t mc_set_ctrl_mode(control_mode_t mode)
{
  motor_handle_t *m = motor_get_handler();
  error_t ret;
  if (!control_mode_is_supported(mode)) { return ERR_CTRL_MODE; }
  if (mode == CTRL_MODE_IDLE)
  {
    ret = mc_disable();
    if (ret == ERR_NONE) { m->ctrl_mode = CTRL_MODE_IDLE; }
    return ret;
  }
  if (motor_fault_is_latched(m) || m->fsm == STATE_FAULT) { return ERR_FAULT_LATCHED; }
  if (foc_fsm_is_calibrating(m->fsm)) { return ERR_CALIBRATING; }
  /* STATE_RUNNING also reserves foreground driver wake-up. */
  if (m->fsm != STATE_IDLE || motor_is_armed(m)) { return ERR_STATE; }

  (void)foc_pid_clear(&m->id_pid);
  (void)foc_pid_clear(&m->iq_pid);
  (void)foc_pid_clear(&m->velocity_pid);
  (void)foc_pid_clear(&m->position_pid);
  m->ctrl_mode = mode;
  return ERR_NONE;
}

error_t mc_enable(void)
{
  return foc_fsm_request_running(motor_get_handler());
}

error_t mc_request_calibration(const mc_calibration_request_t *request,
                               mc_calibration_notify_fn notify, uint16_t tag)
{
  motor_handle_t *m = motor_get_handler();
  fsm_state_t entry = STATE_ELECTRICAL_ALIGNMENT;
  uint32_t irq;
  error_t err;

  s_auto_align_pending = false;
  if (!request) return ERR_NULL;
  if (s_calibration_reply.notify || mc_kth71_cal_active()) return ERR_CALIBRATING;

  irq = __get_PRIMASK();
  __disable_irq();
  if (foc_ident_active(m) || cal_alignment_active(m))
  {
    __set_PRIMASK(irq);
    return ERR_CALIBRATING;
  }
  switch (request->type)
  {
    case MC_CAL_RSLS:
    case MC_CAL_FLUX:
    case MC_CAL_SEQUENCE:
    {
      ident_mode_t mode = IDENT_RSLS;
      if (request->type == MC_CAL_FLUX) mode = IDENT_FLUX;
      if (request->type == MC_CAL_SEQUENCE) mode = IDENT_ALL;
      err = foc_ident_prepare(m, mode, request->config, request->use_existing_alignment);
      entry = STATE_IDENTIFICATION;
      break;
    }
    case MC_CAL_ELECTRICAL_ALIGN:
      err = cal_alignment_prepare(m, request->method);
      break;
    case MC_CAL_ELECTRICAL_VERIFY:
      err = cal_verification_prepare(m);
      break;
    case MC_CAL_ENCODER:
    case MC_CAL_ANTICOGGING:
      err = ERR_NOT_IMPL;
      break;
    default:
      err = ERR_CAL_TYPE;
      break;
  }
  if (err == ERR_NONE) foc_fsm_next_state(m, entry);
  __set_PRIMASK(irq);
  if (err != ERR_NONE) return err;

  m->out.duty_a = m->out.duty_b = m->out.duty_c = 0;
  motor_arm(m);

  irq = __get_PRIMASK();
  __disable_irq();
  /**
   * 检查是否已进入目标状态
   *   - 若未进入，则根据目标状态调用对应开始函数
   *     - 辨识: foc_ident_begin(m)
   *     - 电角度对齐: cal_alignment_begin(m)
   *   - 若未进入，并且 begin 执行失败，则 disarm，并置位 err
   */
  if (m->fsm != entry ||
      !(entry == STATE_IDENTIFICATION ? foc_ident_begin(m) : cal_alignment_begin(m)))
  {
    motor_disarm(m);
    if (m->fsm == entry)
      foc_fsm_next_state(m, motor_fault_is_latched(m) ? STATE_FAULT : STATE_IDLE);
    err = motor_fault_is_latched(m) ? ERR_FAULT_LATCHED : ERR_STATE;
  }
  __set_PRIMASK(irq);

  if (err == ERR_NONE && notify)
  {
    s_calibration_reply.type = (uint8_t)request->type;
    s_calibration_reply.tag = tag;
    s_calibration_reply.notify = notify;
  }
  return err;
}

error_t mc_start_calibration(mc_calibration_type_t type)
{
  mc_calibration_request_t r = {type, CAL_ELEC_ALIGN_METHOD_DEFAULT, NULL, false};
  return mc_request_calibration(&r, NULL, 0u);
}

bool mc_stop_identification(void)
{
  motor_handle_t *m = motor_get_handler();
  uint32_t irq = __get_PRIMASK();

  __disable_irq();
  if (foc_ident_active(m) || (m->fsm == STATE_IDENTIFICATION && motor_is_armed(m)))
    motor_disarm(m);
  if (m->fsm == STATE_IDENTIFICATION)
    foc_fsm_next_state(m, motor_fault_is_latched(m) ? STATE_FAULT : STATE_IDLE);
  __set_PRIMASK(irq);

  return s_calibration_reply.notify &&
         s_calibration_reply.type != MC_CAL_ELECTRICAL_ALIGN &&
         s_calibration_reply.type != MC_CAL_ELECTRICAL_VERIFY;
}

bool mc_alignment_result(cal_alignment_result_t *r)
{
  if (!r) return false;
  if (cal_alignment_result(r)) return true;
  if (cal_alignment_active(motor_get_handler())) return false;
  *r = (cal_alignment_result_t){.error = ERR_STATE};
  r->method = 0xFFu;
  return true;
}

void mc_stop_calibration(void)
{
  motor_handle_t *m = motor_get_handler();
  s_auto_align_pending = false;
  if (foc_fsm_is_calibrating(m->fsm) || foc_ident_active(m) || cal_alignment_active(m))
    (void)mc_disable();
}

error_t mc_disable(void)
{
  motor_handle_t *m = motor_get_handler();
  uint32_t irq;
  s_auto_align_pending = false;

  if (s_kth71_cal.phase != MC_KTH71_CAL_PHASE_IDLE)
  {
    if (s_kth71_cal.phase == MC_KTH71_CAL_PHASE_ANLC)
    {
      (void)KTH71_StopCalibration();
    }
    mc_kth71_cal_reset();
  }

  /* Stop immediately; lifecycle entry and all control execution stay in ISR. */
  irq = __get_PRIMASK(); __disable_irq();
  motor_disarm(m);
  foc_fsm_next_state(m, motor_fault_is_latched(m) ? STATE_FAULT : STATE_IDLE);
  __set_PRIMASK(irq);
  return ERR_NONE;
}

void mc_clear_pid_state(void)
{
  motor_handle_t *m = motor_get_handler();

  (void)foc_pid_clear(&m->id_pid);
  (void)foc_pid_clear(&m->iq_pid);
  (void)foc_pid_clear(&m->velocity_pid);
  (void)foc_pid_clear(&m->position_pid);
}

bool mc_is_enabled(void)
{
  motor_handle_t *m = motor_get_handler();

  return (m->fsm == STATE_RUNNING) && motor_runtime(m)->run_enable == MOTOR_RUN_READY && motor_is_armed(m);
}

control_mode_t mc_get_ctrl_mode(void)
{
  return motor_get_handler()->ctrl_mode;
}

fsm_state_t mc_get_fsm_state(void)
{
  return foc_fsm_get_state(motor_get_handler());
}

error_t mc_try_recover_from_fault(void)
{
  motor_handle_t *m = motor_get_handler();

  if (!motor_fault_is_latched(m))
  {
    return ERR_NO_FAULT;
  }

  motor_fault_clear_latched(m, (fault_t)0xFFFFFFFFu);
  motor_fault_clear_status(m, (fault_t)0xFFFFFFFFu);
  foc_fsm_next_state(m, STATE_IDLE);
  return ERR_NONE;
}

error_t mc_reset_from_exception(void)
{
  motor_handle_t *m = motor_get_handler();

  if (m == NULL)
  {
    return ERR_NULL;
  }

  if (foc_fsm_is_calibrating(m->fsm))
  {
    mc_stop_calibration();
  }

  motor_shutdown(m);
  motor_disarm(m);
  m->out.pwm_enable = 0u;

  motor_fault_clear_latched(m, (fault_t)0xFFFFFFFFu);
  motor_fault_clear_status(m, (fault_t)0xFFFFFFFFu);

  (void)mc_disable();

  (void)foc_pid_clear(&m->id_pid);
  (void)foc_pid_clear(&m->iq_pid);
  (void)foc_pid_clear(&m->velocity_pid);
  (void)foc_pid_clear(&m->position_pid);

  m->ref.id = 0.f;
  m->ref.iq = 0.f;
  m->ref.torque_nm = 0.f;
  m->ref.speed_rad_s = 0.f;
  m->ref.position_rad = m->state.joint.position_rad;

  return ERR_NONE;
}

error_t mc_set_joint_origin(void)
{
  motor_handle_t *m = motor_get_handler();

  if (m->fsm != STATE_IDLE || motor_is_armed(m))
  {
    return ERR_STATE;
  }

  {
    float dir_f = (m->config.param.direction == DIR_CCW) ? -1.0f : 1.0f;

    /* position 为控制系；theta_offset 存传感器系零偏：zero += position * dir */
    m->config.param.theta_offset_rad += m->state.shaft.position_rad * dir_f;
  }
  return ERR_NONE;
}



error_t mc_start_electrical_alignment(cal_elec_align_method_t method)
{
  mc_calibration_request_t r = {MC_CAL_ELECTRICAL_ALIGN, method, NULL, false};
  return mc_request_calibration(&r, NULL, 0u);
}

error_t mc_start_electrical_verification(void)
{
  return mc_start_calibration(MC_CAL_ELECTRICAL_VERIFY);
}

bool mc_kth71_cal_active(void)
{
  return s_kth71_cal.phase != MC_KTH71_CAL_PHASE_IDLE;
}

static void mc_kth71_cal_on_status_update(uint8_t status)
{
  s_kth71_cal.anlc_status = status;
  s_kth71_cal.anlc_status_valid = 1u;

  if ((status == KTH71_ANLC_STATUS_DONE) || (status == KTH71_ANLC_STATUS_FAILED))
  {
    (void)KTH71_StopCalibration();
  }
}

static bool mc_kth71_cal_refresh_status(uint32_t now_us, uint32_t min_interval_us)
{
  uint8_t status;
  uint32_t elapsed_us;

  if (s_kth71_cal.phase != MC_KTH71_CAL_PHASE_ANLC)
  {
    s_kth71_cal.anlc_status = 0x66;
    return false;
  }

  if (s_kth71_cal.last_anlc_poll_us != 0u)
  {
    elapsed_us = now_us - s_kth71_cal.last_anlc_poll_us;
    if (elapsed_us < min_interval_us)
    {
      return false;
    }
  }

  s_kth71_cal.last_anlc_poll_us = now_us;

  if (KTH71_GetCalibrationStatus(&status) != 0)
  {
    s_kth71_cal.anlc_status = 0x77;
    return false;
  }

  mc_kth71_cal_on_status_update(status);
  return true;
}

void mc_kth71_cal_service(void)
{
  (void)mc_kth71_cal_refresh_status(
      dwt_get_ticks_us(),
      MC_KTH71_CAL_STATUS_POLL_MS * 1000u);
}

error_t mc_kth71_cal_start(void)
{
  motor_handle_t *m = motor_get_handler();
  if (foc_fsm_is_calibrating(m->fsm)) return ERR_CALIBRATING;

  if (m == NULL)
  {
    return ERR_NULL;
  }

  if (s_kth71_cal.phase != MC_KTH71_CAL_PHASE_IDLE)
  {
    return ERR_CALIBRATING;
  }

  if (motor_fault_is_latched(m) || (m->fsm == STATE_FAULT))
  {
    return ERR_FAULT_LATCHED;
  }

  s_kth71_cal.anlc_status = KTH71_ANLC_STATUS_IDLE;
  s_kth71_cal.anlc_status_valid = 1u;
  s_kth71_cal.last_anlc_poll_us = 0u;
  s_kth71_cal.phase = MC_KTH71_CAL_PHASE_SPINUP;
  return ERR_NONE;
}

error_t mc_kth71_cal_trigger(void)
{
  if (s_kth71_cal.phase != MC_KTH71_CAL_PHASE_SPINUP)
  {
    return ERR_STATE;
  }

  if (KTH71_StartCalibration() != 0)
  {
    return ERR_SENSOR;
  }

  motor_get_handler()->config.param.electrical_align_valid = 0u;
  s_kth71_cal.phase = MC_KTH71_CAL_PHASE_ANLC;
  s_kth71_cal.anlc_status = KTH71_ANLC_STATUS_RUNNING;
  s_kth71_cal.anlc_status_valid = 1u;
  s_kth71_cal.last_anlc_poll_us = 0u;

  if (KTH71_GetCalibrationStatus(&s_kth71_cal.anlc_status) == 0)
  {
    s_kth71_cal.anlc_status_valid = 1u;
  }

  return ERR_NONE;
}

error_t mc_kth71_cal_stop(void)
{
  int8_t chip_ret = 0;

  if (s_kth71_cal.phase != MC_KTH71_CAL_PHASE_IDLE)
  {
    if (s_kth71_cal.phase == MC_KTH71_CAL_PHASE_ANLC)
    {
      chip_ret = KTH71_StopCalibration();
    }
    mc_kth71_cal_reset();
  }

  return (chip_ret == 0) ? ERR_NONE : ERR_SENSOR;
}

error_t mc_kth71_cal_get_status(uint8_t *status)
{
  if (status == NULL)
  {
    return ERR_NULL;
  }

  *status = s_kth71_cal.anlc_status;
  return ERR_NONE;
}
