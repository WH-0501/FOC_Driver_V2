/* Alignment and verification share motor_runtime_t.cal_job. The requested
 * FSM state is separate: it can change before the disarm notification. */
#if defined(__CC_ARM)
#pragma Ospace
#endif
#include "foc_calibration.h"
#include "foc.h"
#include "board.h"
#include "foc_sense.h"
#include "current_sense.h"
#include "foc_fault.h"
#include "foc_pid.h"
#include "motor.h"
#include "common.h"
#include "math_compat.h"
#include <string.h>
#include <float.h>

/* Fixed commissioning defaults: no per-job configuration copy or heap. */
static const cal_elec_align_cfg_t cfg = {
  ALIGN_ELECTRICAL_ANGLE_RAD, ALIGN_ELECTRICAL_VOLTAGE_D_V,
  ALIGN_ELECTRICAL_VOLTAGE_Q_V, ALIGN_HOLD_MS, ALIGN_SAMPLE_COUNT,
  ALIGN_SAMPLE_INTERVAL_MS, ALIGN_RELOCK_MS, ALIGN_POLARITY_TEST_UQ_V,
  ALIGN_POLARITY_TEST_MS, ALIGN_POLARITY_IQ_MIN_A, ALIGN_ROTOR_ENGAGE_TOL_RAD,
  ALIGN_ROTOR_SPREAD_MAX_RAD, _PI, -_PI * 0.5f, 2.0f, 400.0f, 8u, 36u
};
enum { P_IDLE, P_PREPARED, P_FIRST, P_FORWARD, P_REVERSE, P_BASE,
       P_TO_PROBE, P_PROBE, P_RETURN, P_FINAL, P_SECOND, P_DUAL_RETURN,
       P_POLARITY, P_RELOCK, P_HFI, P_HFI_REST, P_HFI_LOCK,
       P_VERIFY, P_DRAIN, P_DONE, P_COMMIT_LOCK };
enum { A_WAIT, A_LOCK, A_MOVE, A_MOVE_SETTLE, A_HFI };

/**
 * @brief 电角度对齐任务结构体
 * 
 */
static struct {
  cal_alignment_result_t result;
  float saved_offset, angle, ud, uq, raw, offset;
  float first, sum, lo, hi, previous, travel, forward, base, probe;
  float best_metric, best_angle;
  uint32_t wait_us, elapsed_us;
  uint16_t clock_us, index;
  uint16_t over_run;
  float peak_current;
  uint8_t phase, action, samples;
  int8_t saved_direction;
  bool saved_done, flipped, ready, verifying;
  struct { uint16_t tick, period; float sine, cosine, axis_s, axis_c, sum_s, sum_c, minimum; } hfi;
} job;

/* One sample mailbox: never transmit from the ISR. If the foreground cannot
 * consume a sample before the next report, finish with ERR_COMM, not missing data. */
static struct {
  cal_verify_sample_t sample;
  cal_verify_result_t result;
  float previous, mechanical, from, target;
  uint32_t last_report_us;
  uint16_t tick;
  uint8_t leg, stage;
  volatile bool pending;
  bool failed, baseline;
} verify;
static bool verification_step(motor_handle_t *m, uint16_t dt);

static float wrapped(float a) { return angle_normalize(a + _PI) - _PI; }
static float raw_angle(motor_handle_t *m) {
  return angle_normalize(m->state.shaft.angle_rad * (float)m->config.param.pole_pairs);
}
static bool uq_axis(void) {
  return job.result.method == CAL_ELEC_ALIGN_UQ || job.result.method == CAL_ELEC_ALIGN_DUAL_POINT_UQ;
}
static float axis_angle(float a) {
  return angle_normalize(a + (uq_axis() ? cfg.uq_d_axis_offset_rad : 0.0f));
}
bool cal_alignment_active(const motor_handle_t *m) {
  motor_runtime_t *rt = motor_runtime((motor_handle_t *)m);
  return rt && rt->cal_job == MOTOR_CAL_ALIGN;
}

/* No protection/control decisions here. Observe coherent ISR samples before
 * output, retain the largest phase-current sample and evidence of persistence.
 * The foreground trip may see a different sample; do not call this a trip trace. */
static void record_current(const motor_handle_t *m) {
  cal_alignment_diagnostic_t *d = &job.result.diagnostic;
  const motor_phase_current_t *s = &m->state.phase_current;
  float peak = FMAX(fabsf(s->ampere[0]), FMAX(fabsf(s->ampere[1]), fabsf(s->ampere[2])));
  if (job.verifying) return;
  ++d->samples;
  if (!d->valid || peak > job.peak_current) {
    job.peak_current = peak; d->valid = 1u;
    d->peak_us = job.elapsed_us; d->peak_phase = job.phase;
    d->threshold = m->config.limits.sw_ocp;
    for (unsigned k = 0; k < 3; ++k) {
      d->current[k] = s->ampere[k]; d->raw[k] = s->adc_raw[k]; d->offset[k] = s->adc_offset[k];
    }
  }
  if (m->config.limits.sw_ocp > 0.0f && peak > m->config.limits.sw_ocp) {
    if (d->over_count != UINT16_MAX) ++d->over_count;
    if (job.over_run != UINT16_MAX) ++job.over_run;
    if (job.over_run > d->max_run) d->max_run = job.over_run;
  } else job.over_run = 0;
}

/* Prepare a terminal snapshot. It becomes readable only after the common
 * disarm notification clears cal_job, with hardware already off. */
static void finish(motor_handle_t *m, error_t error) {
  motor_runtime_t *rt;
  float raw;
  if (m == NULL) return;
  if (job.verifying) {
    verify.result.error = error;
    job.ready = false; __DMB(); job.phase = P_DONE;
    return;
  }
  rt = motor_runtime(m);
  raw = raw_angle(m);
  if (error != ERR_NONE) {
    if (job.saved_direction == -m->config.param.direction) raw = angle_normalize(-raw);
    m->config.param.theta_elec_offset_rad = job.saved_offset;
    m->config.param.direction = job.saved_direction;
    m->config.param.electrical_align_valid = job.saved_done;
    rt->align_ok = false;
  } else {
    m->config.param.electrical_align_valid = 1u;
    rt->align_ok = true;
    job.result.flags = 1u | 4u | 8u | (job.flipped ? 2u : 0u);
  }
  job.result.error = error;
  job.result.diagnostic.end_phase = job.phase;
  job.result.direction = m->config.param.direction;
  job.result.offset_rad = m->config.param.theta_elec_offset_rad;
  job.result.theta_rad = angle_normalize(raw - m->config.param.theta_elec_offset_rad);
  rt->align_theta_after_rad = job.result.theta_rad;
  rt->open_loop_elec_angle_rad = job.result.theta_rad;
  (void)foc_pid_clear(&m->id_pid); (void)foc_pid_clear(&m->iq_pid);
  job.ready = false;
  __DMB(); job.phase = P_DONE;
}
void cal_alignment_on_disarm(motor_handle_t *m) {
  uint32_t irq = __get_PRIMASK(); __disable_irq();
  if (cal_alignment_active(m)) {
    if (job.phase != P_DONE)
      finish(m, motor_fault_is_latched(m) ? ERR_FAULT_LATCHED : ERR_CANCELLED);
    job.result.diagnostic.fault = (uint32_t)m->fault.latched;
    motor_runtime(m)->cal_job = MOTOR_CAL_OFF;
  }
  __set_PRIMASK(irq);
}
bool cal_alignment_result(cal_alignment_result_t *result) {
  uint32_t irq; bool done;
  if (result == NULL) return false;
  irq = __get_PRIMASK(); __disable_irq();
  done = !job.verifying && job.phase == P_DONE && !cal_alignment_active(motor_get_handler());
  if (done) *result = job.result;
  __set_PRIMASK(irq); return done;
}

/**
 * @brief 电角度对齐准备
 * 
 * 1. 检查是否存在故障
 * 2. 检查是否已准备好: 是否空闲状态, 是否已完成电流零偏校准
 * 
 * @param m 电机句柄
 * @param method 对齐方法
 * @return 错误码
 */
error_t cal_alignment_prepare(motor_handle_t *m, cal_elec_align_method_t method) {
  motor_runtime_t *rt = motor_runtime(m);
  if (m == NULL || rt == NULL) return ERR_NULL;
  if (motor_fault_is_latched(m) || m->fsm == STATE_FAULT) return ERR_FAULT_LATCHED;
  if (m->fsm != STATE_IDLE || motor_is_armed(m) || rt->cal_job != MOTOR_CAL_OFF) return ERR_STATE;
  if (!m->current_offset_cal_done) return ERR_OFFSET_CAL;
  if ((unsigned)method > CAL_ELEC_ALIGN_HFI || m->config.param.pole_pairs == 0u) return ERR_PARAM;
  memset(&job, 0, sizeof(job));
  job.result.method = (uint8_t)method;
  job.saved_offset = m->config.param.theta_elec_offset_rad;
  job.saved_direction = m->config.param.direction;
  job.saved_done = m->config.param.electrical_align_valid == 1u;
  job.angle = cfg.align_angle_rad;
  job.ud = uq_axis() ? 0.0f : cfg.voltage_d_v;
  job.uq = uq_axis() ? cfg.voltage_q_v : 0.0f;
  job.phase = P_PREPARED; rt->cal_job = MOTOR_CAL_ALIGN;
  return ERR_NONE;
}

/**
 * @brief 电角度对齐验证准备
 * 
 * @param m 电机句柄
 * @return 错误码
 */
error_t cal_verification_prepare(motor_handle_t *m) {
  error_t err;
  if (!m) return ERR_NULL;
  if (m->config.param.direction != DIR_CW && m->config.param.direction != DIR_CCW) return ERR_PARAM;
  err = cal_alignment_prepare(m, CAL_ELEC_ALIGN_UD);
  if (err != ERR_NONE) return err;
  memset(&verify, 0, sizeof(verify));
  job.verifying = true;
  verify.target = ALIGN_ELECTRICAL_ANGLE_RAD;
  return ERR_NONE;
}

/**
 * @brief 电角度对齐开始
 * 
 * @param m 电机句柄
 * @return 是否成功
 */
bool cal_alignment_begin(motor_handle_t *m) {
  motor_runtime_t *rt;

  if (!cal_alignment_active(m) || job.phase != P_PREPARED ||
      !motor_is_armed(m) || motor_fault_is_latched(m)) return false;
  
  if (job.verifying) {
    job.phase = P_VERIFY;
    job.clock_us = (uint16_t)board_time_us(); job.ready = true;
    return true;
  }

  rt = motor_runtime(m);
  rt->align_theta_before_rad = m->state.theta_elec_rad;
  rt->align_ok = rt->align_engaged = rt->align_direction_flipped = false;
  m->config.param.electrical_align_valid = 0u;
  rt->align_polarity_test_iq = 0.0f;
  if (m->config.param.direction != DIR_CW && m->config.param.direction != DIR_CCW)
    m->config.param.direction = DIR_CW;
  m->config.param.theta_elec_offset_rad = 0.0f;
  job.clock_us = (uint16_t)board_time_us(); job.ready = true;
  return true;
}

/**
 * @brief 锁定到指定相位
 * 
 * @param phase 相位
 * @param angle 角度
 * @param hold_ms 保持时间
 */
static void lock_at(uint8_t phase, float angle, uint32_t hold_ms) {
  job.phase = phase; job.action = A_LOCK; job.angle = angle_normalize(angle);
  job.wait_us = hold_ms * 1000u; job.samples = 0u;
  job.sum = job.lo = job.hi = 0.0f;
}

/**
 * @brief 移动到指定相位
 * 
 * @param phase 相位
 * @param start 起始角度
 */
static void move(motor_handle_t *m, uint8_t phase, float start) {
  job.phase = phase; job.action = A_MOVE; job.angle = start;
  job.index = 0; job.travel = 0;
  job.previous = m->state.shaft.angle_rad;
  job.wait_us = cfg.sample_interval_ms * 1000u;
}

/**
 * @brief 探针
 * 
 */
static void probe(void) {
  job.phase = P_POLARITY; job.action = A_WAIT;
  job.wait_us = cfg.polarity_test_ms * 1000u;
}

/**
 * @brief 提交
 * 
 */
static void commit(motor_handle_t *m) {
  motor_runtime_t *rt = motor_runtime(m);
  m->config.param.theta_elec_offset_rad = job.offset;
  rt->align_raw_elec_rad = job.raw;
  rt->align_raw_engage_rad = job.probe;
  rt->align_engaged = true;
  job.phase = P_VERIFY; job.action = A_WAIT; job.wait_us = 0;
}

/**
 * @brief 失败
 * 
 * @param error 错误码
 */
static void fail(motor_handle_t *m, error_t error) {
  /* Preserve the specific algorithm result before the common disarm hook. */
  finish(m, error);
  motor_fault_raise(m, FAULT_ALIGN_FAILED);
}

/**
 * @brief 前进
 * 
 */
static void advance(motor_handle_t *m) {
  motor_runtime_t *rt = motor_runtime(m);
  float expected, value;
  switch (job.phase) {
    case P_FIRST:
      if (job.result.method == CAL_ELEC_ALIGN_UQ) {
        job.offset = job.raw; commit(m);
      } else if (job.result.method == CAL_ELEC_ALIGN_UD) move(m, P_FORWARD, cfg.align_angle_rad);
      else lock_at(P_SECOND, cfg.align_angle_rad + cfg.dual_point_delta_rad, cfg.hold_ms);
      break;
    case P_FORWARD: job.forward = job.travel; move(m, P_REVERSE, cfg.align_angle_rad + _2PI); break;
    case P_REVERSE:
      expected = _2PI / (float)m->config.param.pole_pairs;
      if (!(job.forward * job.travel < 0.0f) ||
          fabsf(fabsf(job.forward)-expected) > 0.15f*expected ||
          fabsf(fabsf(job.travel)-expected) > 0.15f*expected) { fail(m, ERR_ALIGIN_FAILED); break; }
      if (job.forward < 0.0f) {
        m->config.param.direction = -m->config.param.direction;
        job.flipped = rt->align_direction_flipped = true;
      }
      lock_at(P_BASE, cfg.align_angle_rad, cfg.hold_ms); break;
    case P_BASE: job.base = job.raw; move(m, P_TO_PROBE, cfg.align_angle_rad); break;
    case P_TO_PROBE: lock_at(P_PROBE, cfg.align_angle_rad + 0.5f*_PI, cfg.hold_ms); break;
    case P_PROBE:
      job.probe = job.raw;
      if (fabsf(wrapped(job.probe-job.base-0.5f*_PI)) > cfg.rotor_engage_tol_rad) { fail(m, ERR_ALIGIN_FAILED); break; }
      move(m, P_RETURN, cfg.align_angle_rad + 0.5f*_PI); break;
    case P_RETURN: lock_at(P_FINAL, cfg.align_angle_rad, cfg.hold_ms); break;
    case P_FINAL:
      if (fabsf(wrapped(job.raw-job.base)) > cfg.rotor_engage_tol_rad) { fail(m, ERR_ALIGIN_FAILED); break; }
      job.offset = angle_normalize(job.raw-job.angle); commit(m); break;
    case P_SECOND: job.base = job.raw; lock_at(P_DUAL_RETURN, cfg.align_angle_rad, cfg.hold_ms); break;
    case P_DUAL_RETURN:
      value = angle_normalize(job.base-axis_angle(cfg.align_angle_rad+cfg.dual_point_delta_rad));
      job.offset = angle_normalize(job.raw-axis_angle(job.angle));
      job.offset = angle_normalize(job.offset+0.5f*wrapped(value-job.offset));
      probe(); break;
    case P_POLARITY:
      value = uq_axis() ? m->state.i_d : m->state.i_q;
      job.result.probe_a = rt->align_polarity_test_iq = value;
      if (fabsf(value) >= cfg.polarity_iq_min_a && value * CURRENT_SENSE_PHASE_POLARITY < 0.0f) {
        if (job.flipped) { fail(m, ERR_ALIGIN_FAILED); break; }
        m->config.param.direction = -m->config.param.direction;
        job.flipped = rt->align_direction_flipped = true;
        /* Recompute BOTH dual samples in the new encoder coordinate system. */
        lock_at(job.result.method == CAL_ELEC_ALIGN_HFI ? P_RELOCK : P_FIRST, job.angle, cfg.relock_ms);
      } else if (job.result.method == CAL_ELEC_ALIGN_HFI) {
        job.ud = cfg.voltage_d_v; lock_at(P_HFI_LOCK, job.angle, cfg.relock_ms);
      } else lock_at(P_COMMIT_LOCK, job.angle, cfg.relock_ms);
      break;
    case P_COMMIT_LOCK: commit(m); break;
    case P_RELOCK: probe(); break;
    case P_HFI_REST: job.raw = raw_angle(m); probe(); break;
    case P_HFI_LOCK: job.offset = angle_normalize(job.raw-job.angle); commit(m); break;
    case P_VERIFY:
      expected = job.result.method == CAL_ELEC_ALIGN_UQ ? 0.0f : axis_angle(job.angle);
      if (fabsf(wrapped(m->state.theta_elec_rad-expected)) > 0.5f) { fail(m, ERR_ALIGIN_FAILED); break; }
      job.phase = P_DRAIN; job.wait_us = 50000u; break;
    case P_DRAIN:
      finish(m, ERR_NONE); break;
    default: fail(m, ERR_STATE); break;
  }
}

/**
 * @brief HFI步进
 * 
 * @param m 电机句柄
 * @return 是否成功
 */
static bool hfi_step(motor_handle_t *m) {
  unsigned t = job.hfi.tick, period = job.hfi.period;
  float sn, cs, magnitude, current, limit = m->config.limits.sw_ocp;
  if (!(limit > 0.0f)) limit = m->config.limits.id_limit;
  current = m->state.i_alpha * job.hfi.axis_c + m->state.i_beta * job.hfi.axis_s;
  if (!(current >= -limit && current <= limit) || !(limit > 0.0f) ||
      !(m->state.i_alpha*m->state.i_alpha + m->state.i_beta*m->state.i_beta <= limit*limit)) {
    fail(m, ERR_SENSOR); return false;
  }
  if (t > 2u * period) {
    job.hfi.sum_s += current * job.hfi.sine;
    job.hfi.sum_c += current * job.hfi.cosine;
  }
  if (t >= (2u + cfg.hfi_cycles) * period) {
    magnitude = 2.0f * sqrtf(job.hfi.sum_s*job.hfi.sum_s + job.hfi.sum_c*job.hfi.sum_c) /
                ((float)period * cfg.hfi_cycles);
    if (magnitude > job.best_metric) { job.best_metric = magnitude; job.best_angle = job.angle; }
    if (magnitude < job.hfi.minimum) job.hfi.minimum = magnitude;
    job.hfi.tick = 0; job.hfi.sum_s = job.hfi.sum_c = 0.0f;
    if (++job.index >= cfg.hfi_scan_steps) {
      /* Reject noise / non-salient response; never bless an arbitrary axis. */
      if (!(job.best_metric > 0.005f) || job.best_metric-job.hfi.minimum < 0.05f*job.best_metric) {
        fail(m, ERR_ALIGIN_FAILED); return false;
      }
      /* HFI is pi-ambiguous. A DC lock and existing polarity/verification stages
       * establish the final encoder offset, including on inverse-salient motors. */
      job.ud = cfg.voltage_d_v; job.uq = 0.0f;
      lock_at(P_HFI_REST, job.best_angle, cfg.relock_ms);
      return true;
    }
    t = 0;
  }
  if (!t) {
    job.angle = _PI*(float)job.index/(float)cfg.hfi_scan_steps;
    foc_sincos_shared(job.angle, &job.hfi.axis_s, &job.hfi.axis_c);
  }
  foc_sincos_shared(_2PI*(float)(t % period)/(float)period, &sn, &cs);
  job.hfi.sine = sn; job.hfi.cosine = cs;
  foc_voltage(m, 0.0f, cfg.hfi_voltage_v*sn, job.angle);
  job.hfi.tick = (uint16_t)(t + 1u);
  return job.phase != P_DONE && cal_alignment_active(m);
}

/**
 * @brief 电角度对齐步进
 * 
 * @param m 电机句柄
 * @return 是否成功
 */
bool cal_alignment_step(motor_handle_t *m) {
  uint16_t now, dt;
  float ud, uq, angle, raw, delta;
  if (!cal_alignment_active(m) || job.phase == P_DONE) return false;
  if (!job.ready) { record_current(m); return true; }
  if (motor_fault_is_latched(m) || !motor_is_armed(m)) return false;
  now = (uint16_t)board_time_us(); dt = (uint16_t)(now-job.clock_us); job.clock_us = now;
  job.elapsed_us += dt;
  record_current(m);
  if (job.elapsed_us > 30000000u) { fail(m, ERR_TIMEOUT); return false; }
  if (job.verifying) return verification_step(m, dt);
  if (job.phase == P_PREPARED) {
    if (job.result.method == CAL_ELEC_ALIGN_HFI) {
      job.phase = P_HFI; job.action = A_HFI; job.best_metric = -1.0f;
      job.hfi.minimum = FLT_MAX;
      job.hfi.period = (uint16_t)(1.0f/(cfg.hfi_freq_hz*FOC_CURRENT_PERIOD_S)+0.5f);
      if (job.hfi.period < 8u || !(m->state.vbus_filtered > 2.0f*cfg.hfi_voltage_v) ||
          !(cfg.hfi_voltage_v <= m->config.limits.vd_limit)) { fail(m, ERR_PARAM); return false; }
    } else lock_at(P_FIRST, cfg.align_angle_rad,
                   job.result.method == CAL_ELEC_ALIGN_UQ ? ALIGN_HOLD_MS_DEX : cfg.hold_ms);
  }
  if (job.action == A_HFI) {
    if (dt < 0.5f*FOC_CURRENT_PERIOD_S*1e6f || dt > 1.5f*FOC_CURRENT_PERIOD_S*1e6f) {
      fail(m, ERR_TIMEOUT); return false;
    }
    return hfi_step(m);
  }
  ud = job.ud; uq = job.uq; angle = job.angle;
  if (job.phase == P_POLARITY) {
    if (uq_axis()) ud = cfg.polarity_test_uq_v; else uq = cfg.polarity_test_uq_v;
  } else if (job.phase == P_DRAIN) ud = uq = 0.0f;
  foc_voltage(m, uq, ud, angle_normalize(angle));
  if (!cal_alignment_active(m)) return false; /* modulation failure may disarm */
  if (job.wait_us > dt) { job.wait_us -= dt; return true; }
  job.wait_us = 0;
  if (job.action == A_MOVE || job.action == A_MOVE_SETTLE) {
    job.travel += wrapped(m->state.shaft.angle_rad-job.previous);
    job.previous = m->state.shaft.angle_rad;
    if (job.action == A_MOVE_SETTLE) { advance(m); return job.phase != P_DONE; }
    if (++job.index <= 360u) {
      float distance = job.phase == P_FORWARD ? _2PI : job.phase == P_REVERSE ? -_2PI :
                       job.phase == P_TO_PROBE ? 0.5f*_PI : -0.5f*_PI;
      float start = job.phase == P_REVERSE ? cfg.align_angle_rad+_2PI :
                    job.phase == P_RETURN ? cfg.align_angle_rad+0.5f*_PI : cfg.align_angle_rad;
      job.angle = start + distance*(float)job.index/360.0f;
      job.wait_us = cfg.sample_interval_ms*1000u;
    } else { job.action = A_MOVE_SETTLE; job.wait_us = cfg.hold_ms*1000u; }
  } else if (job.action == A_LOCK) {
    raw = raw_angle(m);
    if (!job.samples) job.first = raw;
    delta = wrapped(raw-job.first); job.sum += delta;
    if (delta < job.lo) job.lo = delta;
    if (delta > job.hi) job.hi = delta;
    if (++job.samples < cfg.sample_count) job.wait_us = cfg.sample_interval_ms*1000u;
    else {
      job.raw = angle_normalize(job.first+job.sum/(float)job.samples);
      if (job.hi-job.lo > cfg.rotor_spread_max_rad) fail(m, ERR_ALIGIN_SPREAD_OUT);
      else advance(m);
    }
  } else advance(m);
  return job.phase != P_DONE;
}

void cal_elec_align_cfg_default(cal_elec_align_cfg_t *out)
{
  if (out != NULL) *out = cfg;
}

/* Verification runs in the same state and uses the same disarm/result boundary
 * as alignment. Parameters and alignment-valid flags are never modified. */
static bool verification_step(motor_handle_t *m, uint16_t dt)
{
  float mech, error;
  bool settled;
  foc_voltage(m, 0.0f, ALIGN_ELECTRICAL_VOLTAGE_D_V, angle_normalize(verify.target));
  if (!cal_alignment_active(m)) return false;
  if (job.wait_us > dt) { job.wait_us -= dt; return true; }
  job.wait_us = 5000u;
  mech = m->state.shaft.angle_rad;
  if (!(mech >= 0.0f && mech < _2PI) ||
      !(m->state.theta_elec_rad >= 0.0f && m->state.theta_elec_rad < _2PI)) {
    finish(m, ERR_SENSOR); return false;
  }
  if (verify.baseline) verify.mechanical += wrapped(mech-verify.previous);
  verify.previous = mech;
  settled = (verify.stage == 0u && verify.tick == 139u) ||
            (verify.stage == 2u && verify.tick == 199u);
  if (settled && !verify.baseline) { verify.baseline = true; verify.mechanical = 0; }
  error = wrapped(m->state.theta_elec_rad - angle_normalize(verify.target));
  if (settled || job.elapsed_us-verify.last_report_us >= 50000u) {
    cal_verify_sample_t *s = &verify.sample;
    if (verify.pending) { finish(m, ERR_COMM); return false; }
    s->sequence = verify.result.samples++;
    s->elapsed_ms = job.elapsed_us/1000u;
    s->phase = verify.stage == 0u ? 0u : (verify.leg < 4u ? 1u : 2u);
    s->settled = settled;
    s->target_rad = angle_normalize(verify.target); s->measured_rad = m->state.theta_elec_rad;
    s->error_rad = error; s->mechanical_rad = verify.mechanical;
    s->expected_mechanical_rad = (verify.target-ALIGN_ELECTRICAL_ANGLE_RAD)/(float)m->config.param.pole_pairs;
    if (settled) {
      verify.result.max_error = FMAX(verify.result.max_error, fabsf(error));
      if (fabsf(error) > ALIGN_ROTOR_ENGAGE_TOL_RAD ||
          fabsf(verify.mechanical-s->expected_mechanical_rad) > 0.15f*_2PI/m->config.param.pole_pairs)
        verify.failed = true;
    }
    verify.last_report_us = job.elapsed_us;
    __DMB(); verify.pending = true;
  }
  ++verify.tick;
  if ((verify.stage == 0u && verify.tick >= 140u) || (verify.stage == 2u && verify.tick >= 200u)) {
    if (verify.stage == 2u && ++verify.leg >= 8u) {
      finish(m, verify.failed ? ERR_ALIGIN_FAILED : ERR_NONE); return false;
    }
    verify.from = verify.target; verify.tick = 0; verify.stage = 1u;
  } else if (verify.stage == 1u && verify.tick >= 90u) { verify.stage = 2u; verify.tick = 0; }
  if (verify.stage == 1u)
    verify.target = verify.from + (verify.leg < 4u ? 0.5f*_PI : -0.5f*_PI)*(verify.tick+1u)/90.0f;
  return true;
}

/**
 * @brief 电角度对齐验证样本
 * 
 * @param sample 样本
 * @param consume 是否消费
 * @return 是否成功
 */
bool cal_verification_sample(cal_verify_sample_t *sample, bool consume)
{
  uint32_t irq; bool available;
  if (!sample && !consume) return false;
  irq = __get_PRIMASK(); __disable_irq();
  available = job.verifying && verify.pending;
  if (available) { if (sample) *sample = verify.sample; if (consume) verify.pending = false; }
  __set_PRIMASK(irq); return available;
}
bool cal_verification_result(cal_verify_result_t *result)
{
  uint32_t irq; bool done;
  if (!result) return false;
  irq = __get_PRIMASK(); __disable_irq();
  done = job.verifying && job.phase == P_DONE && !cal_alignment_active(motor_get_handler()) && !verify.pending;
  if (done) *result = verify.result;
  __set_PRIMASK(irq); return done;
}
