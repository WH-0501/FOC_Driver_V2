#if defined(__CC_ARM)
#pragma Ospace
#endif
#include "foc_identification.h"
#include "motor.h"
#include "foc.h"
#include "foc_fault.h"
#include "board.h"
#include "at32_foc_timing.h"
#include "common.h"
#include "dwt_profile_delay.h"
#include <float.h>
#include <math.h>
#include <string.h>

static ident_engine_t engine;
static motor_param_t original;
static uint32_t previous_ticks;
static bool have_previous;
static volatile bool ready;
static error_t completion_error;

void foc_ident_defaults(motor_handle_t *m, ident_config_t *c) {
  static const ident_config_t defaults = {0.3f, 3.0f, 0.2f, 400.0f, 20.0f, 1.0f, 30.0f};
  /* Conservative starting values, still subject to every configured limit. */
  (void)m;
  *c = defaults;
}

bool foc_ident_active(const motor_handle_t *m) {
  motor_runtime_t *rt = motor_runtime((motor_handle_t *)m);
  return rt && rt->cal_job == MOTOR_CAL_IDENT;
}

/* Report an algorithm failure; the FSM shuts down in this same ISR tick.
 * Only the hardware disarm notification clears cal_job. */
static bool fail(ident_error_t why) {
  ident_engine_abort(&engine, why);
  return false;
}

void foc_ident_on_disarm(motor_handle_t *m) {
  uint32_t irq;
  if (!foc_ident_active(m)) return;
  irq = __get_PRIMASK(); __disable_irq();
  ident_engine_abort(&engine, m->fault.latched ? IDENT_EXTERNAL : IDENT_OK);
  completion_error = engine.stage == IDENT_CANCELLED ? ERR_CANCELLED :
      engine.stage != IDENT_FAILED ? ERR_NONE :
      engine.error == IDENT_EXTERNAL && m->fault.latched ? ERR_FAULT_LATCHED :
      engine.error == IDENT_TIMEOUT ? ERR_TIMEOUT : ERR_FAIL;
  ready = false; motor_runtime(m)->cal_job = MOTOR_CAL_OFF;
  m->state.v_d = m->state.v_q = 0;
  __set_PRIMASK(irq);
}

static error_t admission(motor_handle_t *m, const ident_config_t *c, bool use_existing_alignment) {
  motor_runtime_t *rt = motor_runtime(m);
  float bus = m->state.vbus_filtered;
  if (!rt || m != motor_get_handler()) return ERR_PARAM;
  if (m->fault.latched || m->fault.status || m->fsm == STATE_FAULT) return ERR_FAULT_LATCHED;
  if (rt->cal_job != MOTOR_CAL_OFF || m->fsm != STATE_IDLE || motor_is_armed(m)) return ERR_STATE;
  if (!m->current_offset_cal_done) return ERR_OFFSET_CAL;
  const motor_param_t *p = &m->config.param;
  if ((p->electrical_align_valid != 1u && !use_existing_alignment) ||
      (p->direction != DIR_CW && p->direction != DIR_CCW) || !p->pole_pairs ||
      !(p->theta_elec_offset_rad >= 0.0f && p->theta_elec_offset_rad < _2PI))
    return ERR_ALIGIN_FAILED;
  if (!finite_f(bus) || !(bus > 1) || !finite_f(m->state.shaft.velocity_rad_s) ||
      fabsf(m->state.shaft.velocity_rad_s) > 0.5f) return ERR_STATE;
  if (!(c->current_trip_a <= m->config.limits.id_limit) ||
      !(c->current_trip_a <= m->config.limits.iq_limit) ||
      (m->config.limits.sw_ocp > 0 && c->current_trip_a > m->config.limits.sw_ocp) ||
      !(c->voltage_v <= m->config.limits.vd_limit) || !(c->voltage_v <= m->config.limits.vq_limit) ||
      !(c->voltage_v < 0.9f*bus*AT32_FOC_CURRENT_MAX_DUTY*ONE_DIV_SQRT_3) ||
      !(c->speed_trip_rad_s < MAX_VELOCITY_RAD_S)) return ERR_PARAM;
  return ERR_NONE;
}

error_t foc_ident_prepare(motor_handle_t *m, ident_mode_t mode, const ident_config_t *cfg,
                         bool use_existing_alignment) {
  ident_config_t c;
  ident_result_t seed;
  error_t err;
  if (!m) return ERR_NULL;
  if (cfg) c = *cfg; else foc_ident_defaults(m, &c);
  err = admission(m, &c, use_existing_alignment); if (err != ERR_NONE) return err;
  seed.rs = m->config.param.phase_resistance; seed.ld = m->config.param.inductance_d;
  seed.lq = m->config.param.inductance_q; seed.flux = 0; seed.valid = 0;
  /* MC masks interrupts while preparing the request. Engine start validates before modifying
   * the previous result, so rejected requests preserve it. */
  if (!ident_engine_start(&engine, &c, mode, FOC_CURRENT_PERIOD_S,
                          m->config.param.pole_pairs, &seed, m->state.shaft.position_rad)) return ERR_PARAM;
  original = m->config.param;
  have_previous = false; ready = false;
  completion_error = ERR_NONE;
  __DMB(); motor_runtime(m)->cal_job = MOTOR_CAL_IDENT;
  return ERR_NONE;
}

/* MC publishes the prepared state before waking the driver. ISR ticks during
 * wake-up must neither measure nor write PWM. Called under the request lock. */
bool foc_ident_begin(motor_handle_t *m) {
  if (!foc_ident_active(m)) return false; /* Preserve a cancellation/fault during wake-up. */
  if (!motor_is_armed(m) || m->fault.latched) {
    ident_engine_abort(&engine, IDENT_EXTERNAL);
    return false;
  }
  ready = true;
  return true;
}

void foc_ident_status(foc_ident_status_t *s) {
  uint32_t irq;
  if (!s) return;
  irq = __get_PRIMASK(); __disable_irq();
  s->stage = engine.stage; s->error = engine.error; s->result = engine.result;
  s->completion_error = completion_error;
  s->diagnostic = engine.diagnostic;
  s->elapsed_ms = (uint32_t)((float)engine.total*engine.dt*1000.0f);
  __set_PRIMASK(irq);
}

error_t foc_ident_apply(motor_handle_t *m) {
  uint32_t irq;
  error_t ret = ERR_STATE;
  if (!m || m != motor_get_handler()) return ERR_NULL;
  irq = __get_PRIMASK(); __disable_irq();
  if (!foc_ident_active(m) && engine.stage == IDENT_DONE && engine.result.valid &&
      m->fsm == STATE_IDLE && !motor_is_armed(m) && !m->fault.latched &&
      memcmp(&original, &m->config.param, sizeof(original)) == 0) {
    if (engine.result.valid & 1u) {
      m->config.param.phase_resistance = engine.result.rs;
      m->config.param.inductance_d = engine.result.ld;
      m->config.param.inductance_q = engine.result.lq;
    }
    if (engine.result.valid & 2u) m->config.param.flux_linkage = engine.result.flux;
    original = m->config.param; ret = ERR_NONE;
  }
  __set_PRIMASK(irq); return ret;
}

/**
 * @brief 辨识运行中断.
 * 
 * @param m 电机句柄
 * @return 是否成功
 */
bool foc_ident_run_isr(motor_handle_t *m) {
  ident_sample_t s;
  ident_output_t out;
  float bus, sn, cs, alpha, beta, a, b, c;
  uint32_t now;

  if (!foc_ident_active(m)) return false; // 已处于辨识状态
  if (m->fault.latched) return fail(IDENT_EXTERNAL); 
  if (!ready) return true;
  if (!motor_is_armed(m)) return fail(IDENT_EXTERNAL);

  now = dwt_get_ticks();
  /**
   * Subtract raw cycles BEFORE converting: CYCCNT wraps every ~24 seconds. 
   * 判断周期是否还是一个电流环：
   *   允许区间是 0.5~1.5 个电流环周期。少一拍、多插一拍、或本拍耗时把下一次调用挤出这个窗口，都记 IDENT_TIMING。
   *   电阻用直流窗口平均，电感用整周期解调，磁链对 dt 做积分，节拍不稳这三种算法都会偏。
   *   have_previous 在 prepare 里清掉，所以刚 begin 的第一拍只打时间戳，不判断间隔。
   */
  if (have_previous && (
      dwt_ticks_to_us(now-previous_ticks) < (uint32_t)(0.5f * FOC_CURRENT_PERIOD_S * 1e6f) ||
      dwt_ticks_to_us(now-previous_ticks) > (uint32_t)(1.5f * FOC_CURRENT_PERIOD_S * 1e6f))) {
    return fail(IDENT_TIMING);
  }
  previous_ticks = now; have_previous = true;

  /**
   * 检查母线电压:
   *   母线必须是有限数且大于 1 V。配置了欠压或过压阈值（阈值大于 0 才启用）时，母线还要落在阈值内。最后一项是调制余量
   *     Vinj < 0.9 * Vbus * Dmax * 1/sqrt(3)
   *   其中：
   *     Vbus: 母线电压
   *     Dmax: 最大占空比
   *     1/sqrt(3): 线性区内相电压矢量上限系数
   * 
   * 检查电流:
   *   电流必须是有限数且大于 0 A。
   *   phase_peak 是三相绝对值的最大值
   * 
   * 检查电角度:
   */
  bus = m->state.vbus_filtered;
  if (!finite_f(bus) || !(bus > 1) ||
      (m->config.limits.vbus_uv_threshold > 0 && bus < m->config.limits.vbus_uv_threshold) ||
      (m->config.limits.vbus_ov_threshold > 0 && bus > m->config.limits.vbus_ov_threshold) ||
      !(engine.cfg.voltage_v < 0.9f * bus * AT32_FOC_CURRENT_MAX_DUTY * ONE_DIV_SQRT_3)) {
    return fail(IDENT_VOLTAGE);
  }
  s.id = m->state.i_d; s.iq = m->state.i_q;
  s.speed = m->state.shaft.velocity_rad_s; s.position = m->state.shaft.position_rad;
  s.phase_peak = 0;
  for (unsigned i = 0; i < 3; i++) {
    float a = m->state.phase_current.ampere[i];
    if (!finite_f(a)) { return fail(IDENT_NONFINITE); }
    s.phase_peak = FMAX(s.phase_peak, fabsf(a));
  }
  if (!finite_f(m->state.theta_elec_rad)) { return fail(IDENT_NONFINITE); }

  /* Match the board's integer CCR truncation before reconstructing the previous
   * PWM command. This is the ideal bridge voltage, excluding device/deadtime drops. 
   * 
   * 读取上一拍占空比，重构产生本拍响应的 Vd、Vq
   *
   * 占空比先限制在 [0, Dmax]. 然后按定时器写法截断:
   *     CCR = D * TIMER_ARR
   * 比较寄存器只存整数，小数被丢掉。辨识若用没截断的占空比，电阻和阻抗的电压端会系统性偏大。
   * 注释: 理想桥臂电压，不含开关管压降和死区。
   * 
   * 截断后再变回相对母线的电压，并做幅值不变的反 clarke：
   *     uα = (2ua - ub - uc) / 3
   *     uβ = (ub - uc) / sqrt(3)
   */
  a = m->out.duty_a; b = m->out.duty_b; c = m->out.duty_c; // 上一拍占空比
  if (!(a >= 0 && a <= AT32_FOC_CURRENT_MAX_DUTY) ||
      !(b >= 0 && b <= AT32_FOC_CURRENT_MAX_DUTY) ||
      !(c >= 0 && c <= AT32_FOC_CURRENT_MAX_DUTY)) return fail(IDENT_VOLTAGE);
  a = (float)(uint32_t)(a * (float)AT32_FOC_TIMER_ARR);
  b = (float)(uint32_t)(b * (float)AT32_FOC_TIMER_ARR);
  c = (float)(uint32_t)(c * (float)AT32_FOC_TIMER_ARR);
  alpha = (2 * a - b - c) * bus / (3.0f * (float)AT32_FOC_TIMER_ARR);
  beta = (b - c) * bus * (ONE_DIV_SQRT_3 / (float)AT32_FOC_TIMER_ARR);
  foc_sincos_shared(m->state.theta_elec_rad, &sn, &cs);
  s.vd = alpha * cs + beta * sn; 
  s.vq = -alpha * sn + beta * cs;

  out = ident_engine_step(&engine, &s);
  if (!ident_engine_active(&engine)) return false;

  if (!motor_is_armed(m)) { return fail(IDENT_EXTERNAL); }
  m->state.v_d = out.vd; m->state.v_q = out.vq;
  foc_voltage(m, out.vq, out.vd, m->state.theta_elec_rad);
  
  if (m->fault.latched || !motor_is_armed(m)) return fail(IDENT_EXTERNAL);
  return true;
}
