#if defined(__CC_ARM)
#pragma Ospace
#endif
#include "ident_engine.h"
#include "foc_math.h"
#include <float.h>
#include <math.h>
#include <string.h>

bool ident_engine_active(const ident_engine_t *e) {
  return e && e->stage >= IDENT_RS_LOW && e->stage <= IDENT_FLUX_SAMPLE;
}
void ident_engine_abort(ident_engine_t *e, ident_error_t error) {
  if (!ident_engine_active(e)) return;
  e->diagnostic.failed_stage = (uint8_t)e->stage;
  e->error = error; e->stage = error == IDENT_OK ? IDENT_CANCELLED : IDENT_FAILED;
  e->result.valid = 0;
}
static void stage(ident_engine_t *e, ident_stage_t next) {
  e->stage = next; 
  e->tick = e->n = e->dc_tick = 0;
  e->sum_i = e->sum_v = e->sum_i2 = e->l_first = 0;
  e->sum_s = e->sum_c = e->sum_vs = e->sum_vc = 0;
  e->vd_int = e->vq_int = 0;
}
bool ident_engine_start(ident_engine_t *e, const ident_config_t *c, ident_mode_t mode,
                        float dt, unsigned pp, const ident_result_t *seed, float pos) {
  if (!e || !c || !range(dt, 0.00001f, 0.001f) || pp == 0 || pp > 255 ||
      !finite_f(pos) || mode < IDENT_RSLS || mode > IDENT_ALL ||
      !range(c->current_a, 0.02f, 50) || !range(c->voltage_v, 0.05f, 100) ||
      !range(c->injection_v, 0.01f, c->voltage_v) ||
      !range(c->injection_hz, 20, 0.05f / dt) ||
      !range(c->current_trip_a, 1.5f*c->current_a, 100) ||
      !range(c->speed_rad_s, 2, 200) ||
      !range(c->speed_trip_rad_s, 1.25f*c->speed_rad_s, 300)) return false;

  if (mode == IDENT_FLUX && (!seed || !range(seed->rs, 0.0001f, 100) ||
      !range(seed->ld, 0.0000001f, 1) || !range(seed->lq, 0.0000001f, 1))) return false;

  memset(e, 0, sizeof(*e));
  e->cfg = *c; 
  e->mode = mode; 
  e->dt = dt; // 电流环周期
  e->pole_pairs = (float)pp; 
  e->origin = pos; // 起始位置, 输出轴机械角度
  e->period = (uint32_t)(1.0f / (dt * c->injection_hz) + 0.5f);
  /* Keep at least 32 whole cycles and about 80 ms per lock-in window. */
  uint32_t min_samples = (uint32_t)(0.08f / dt + 0.5f);
  uint32_t cycles = (min_samples + e->period - 1u) / e->period;
  e->l_window_ticks = FMAX(32u, cycles) * e->period;
  e->dc_period = (uint32_t)(0.01f / dt + 0.5f); // 10ms 里有多少个电流环样本, +0.5f 截成整数
  e->static_speed_trip_samples = (uint16_t)(0.002f / dt + 0.5f); // 2 ms
  if (mode == IDENT_FLUX) e->result = *seed;
  e->result.valid = 0;
  stage(e, mode == IDENT_FLUX ? IDENT_SPIN : IDENT_RS_LOW);
  return true;
}
static ident_output_t fail(ident_engine_t *e, ident_error_t why) {
  ident_output_t zero = {0, 0}; ident_engine_abort(e, why); return zero;
}

/**
 * @brief 计算 Rs
 * 
 * 采集满 20 个 10ms 采样块后，计算 Rs.
 * 
 * 20个块均值的总体方差 = E[x^2] - (E[x])^2
 * 
 * E[x] = (x1 + x2 + ... + xn) / n
 * E[x^2] = (x1^2 + x2^2 + ... + xn^2) / n
 * 
 * @param e 
 */
static void finish_rs(ident_engine_t *e) {
  float i = e->sum_i / (float)e->n; // 均值和再求采样块均值
  float v = e->sum_v / (float)e->n;
  float target = e->cfg.current_a * (e->stage == IDENT_RS_LOW ? 0.5f : 1.0f);
  float variance = e->sum_i2 / (float)e->n - i*i; // 20个块均值的总体方差

  /**
   * |i − target| > 0.05 × target: 平均电流偏离目标超过 5%
   * 
   * variance > 0.0025 × target²: 20个块均值的总体方差超过目标的 0.25%
   * 
   * 即：目标电流 1A 时，平均电流要落在 0.95A ~ 1.05A 之间
   */
  ident_error_t error = fabsf(i - target) > 0.05f * target ? IDENT_RS_CURRENT :
      variance > 0.0025f*target*target ? IDENT_RS_UNSTABLE : IDENT_OK;

  e->diagnostic.rs_stage = (uint8_t)e->stage;
  e->diagnostic.current_a = i; // 平均电流
  e->diagnostic.voltage_v = v; // 平均电压
  e->diagnostic.spread_a = sqrtf(FMAX(0.0f, variance));
  if (error != IDENT_OK) {
    /* Keep regulating and remeasure a complete window, with a bounded deadline.
     * Never accept an off-target current merely because its mean is measurable. */
    if ((float)e->tick * e->dt >= 3.0f - e->dt) ident_engine_abort(e, error);
    e->n = 0; 
    e->sum_i = e->sum_i2 = e->sum_v = 0;
    return;
  }
  if (e->stage == IDENT_RS_LOW) {
    e->low_i = i; 
    e->low_v = v; 
    stage(e, IDENT_RS_HIGH);
  } else {
    // 计算电阻 R = (Vhigh - Vlow) / (Ihigh - Ilow)
    float r = (v - e->low_v)/(i - e->low_i);
    // if (!range(r, 0.0001f, 100)) { ident_engine_abort(e, IDENT_SIGNAL); return; }
    e->result.rs = r;
    // 电感注入幅值, 在下一步 IDENT_LD 中使用
    e->amplitude = FMIN(e->cfg.injection_v, 0.5f * r * e->cfg.current_a); // 幅值限制在电压限制和电阻计算的 0.5 倍之间
    stage(e, IDENT_LD);
  }
}

static void finish_l(ident_engine_t *e, bool last) {
  float n = (float)e->n;
  float n2 = n*n;
  float i2 = e->sum_s*e->sum_s + e->sum_c*e->sum_c;
  float v2 = e->sum_vs*e->sum_vs + e->sum_vc*e->sum_vc;
  /* Paired voltage/current phasors share the sample reference. Common timing
   * rotation and amplitude normalization both cancel in the magnitude ratio. */
  if (!(i2 > (0.25f*0.000025f)*n2) || !(v2 > (0.25f*0.00000001f)*n2)) {
    ident_engine_abort(e, IDENT_L_SIGNAL); return;
  }
  float z2 = v2/i2;
  float r2 = e->result.rs*e->result.rs;
  if (!(z2 > 1.04f*r2)) {
    ident_engine_abort(e, IDENT_L_REACTIVE); return;
  }
  float l = sqrtf(z2-r2)*(e->dt*(float)e->period*(1.0f/_2PI));
  if (!range(l, 0.0000001f, 1)) { ident_engine_abort(e, IDENT_L_REACTIVE); return; }
  if (!last) {
    e->l_first = l; e->n = 0;
    e->sum_s = e->sum_c = e->sum_vs = e->sum_vc = 0;
    return;
  }
  /* Check the two independent estimates before averaging. */
  if (fabsf(l-e->l_first) > 0.1f*FMAX(l,e->l_first)) {
    ident_engine_abort(e, IDENT_L_UNSTABLE); return;
  }
  l = 0.5f*(l+e->l_first);
  if (e->stage == IDENT_LD) { e->result.ld = l; stage(e, IDENT_LQ); }
  else {
    e->result.lq = l;
    if (e->mode == IDENT_ALL) stage(e, IDENT_SPIN);
    else { e->result.valid = 1; stage(e, IDENT_DONE); }
  }
}

ident_output_t ident_engine_step(ident_engine_t *e, const ident_sample_t *s) {
  ident_output_t out = {0, 0};
  float time, magnitude;

  if (!ident_engine_active(e)) return out;
  if (!s || !finite_f(s->id) || !finite_f(s->iq) || !finite_f(s->speed) ||
      !finite_f(s->position) || !finite_f(s->phase_peak) ||
      !finite_f(s->vd) || !finite_f(s->vq)) return fail(e, IDENT_NONFINITE);
  if (s->phase_peak >= e->cfg.current_trip_a ||
      s->id * s->id + s->iq * s->iq >= e->cfg.current_trip_a * e->cfg.current_trip_a)
    return fail(e, IDENT_CURRENT); // 电流超限

  float speed = fabsf(s->speed);
  float motion_value = speed;
  ident_motion_kind_t motion_kind = IDENT_MOTION_NONE;

  // 安全检查: 速度超限、静止位移超限、静止速度超限
  if (speed >= e->cfg.speed_trip_rad_s) { // 速度超限
    motion_kind = IDENT_MOTION_SPEED_TRIP;
  } else if (e->stage <= IDENT_LQ) { // 只在 Rs 和 Ld/Lq 阶段进行静止位移和静止速度判断, 磁链阶段不进行判断
    float travel = fabsf(s->position - e->origin) * e->pole_pairs; 
    if (travel > 0.12f) { // 相对起始位置电角度位移超过 0.12rad 则标记为静止位移超限
      motion_kind = IDENT_MOTION_STATIC_TRAVEL;
      motion_value = travel;
    } else {
      /* Encoder count steps can briefly exceed the stationary quality limit.
       * Confirm sustained speed; hard speed and travel still trip immediately. 
       * 轴速度连续高于 1rad/s, 持续超过 2ms 则判断禁止速度超限
       */
      e->static_speed_samples = speed > 1.0f ? e->static_speed_samples + 1u : 0u;
      if (e->static_speed_samples >= e->static_speed_trip_samples)
        motion_kind = IDENT_MOTION_STATIC_SPEED;
    }
  }
  if (motion_kind != IDENT_MOTION_NONE) {
    e->diagnostic.motion_kind = (uint8_t)motion_kind;
    e->diagnostic.motion_value = motion_value;
    return fail(e, IDENT_MOTION);
  }

  if (++e->total * e->dt > 30.0f) return fail(e, IDENT_TIMEOUT);
  time = (float)e->tick * e->dt;
  if (e->stage == IDENT_RS_LOW || e->stage == IDENT_RS_HIGH) {
    // 低电流目标是 0.5 * 电流设定值, 高电流目标是 1.0 * 电流设定值
    float target = e->cfg.current_a * (e->stage == IDENT_RS_LOW ? 0.5f : 1.0f);
    /** 
     * Voltage integrator works without pre-existing motor/PID parameters. 
     * 电压 vd_int 限制在 ±voltage_v
     */
    e->vd_int = clip(e->vd_int + 5.0f * e->cfg.voltage_v / e->cfg.current_a *
                    (target-s->id) * e->dt, e->cfg.voltage_v);
    out.vd = e->vd_int;
    if (time >= 0.8f) { // 前 0.8s 只调节，不统计,之后每个样本累加 id 和施加的 vd。每 10 ms（dc_period）结成一个块均值
      /* Rs is a DC measurement. Evaluate 20 consecutive 10 ms block means,
       * not the variance of raw PWM/ADC samples. AC Ld/Lq samples stay unfiltered.
       * sum_s/sum_vs are block accumulators here, demodulators in the L stages. */
      e->sum_s += s->id; 
      e->sum_vs += s->vd;
      // dc_tick 是当前这个 10ms 周期已采样的样本数; dc_period 是 10ms 里有多少个电流环样本
      if (++e->dc_tick >= e->dc_period) { // 计数周期满, 计算平均值
        float i = e->sum_s / (float)e->dc_tick; // 电流均值
        e->sum_i += i; 
        e->sum_i2 += i*i; // 均值平方和
        e->sum_v += e->sum_vs / (float)e->dc_tick; // 电压均值
        e->sum_s = e->sum_vs = 0; 
        e->dc_tick = 0;
        if (++e->n >= 20u) { // 20 个采样块后（每个采样块10ms，即200个点，共4000个采样点）, 计算 Rs
          ident_stage_t previous = e->stage;
          finish_rs(e);
          if (e->stage != previous) {
            if (e->stage == IDENT_LD) e->vd_int = out.vd;
            else out.vd = 0;
            return out;
          }
        }
      }
    }
  } else if (e->stage == IDENT_LD || e->stage == IDENT_LQ) {
    float phase = _2PI * (float)(e->tick % e->period) / (float)e->period;
    float sn, cs;
    foc_sincos_shared(phase, &sn, &cs);
    float i = e->stage == IDENT_LD ? s->id : s->iq;
    float v = e->stage == IDENT_LD ? s->vd : s->vq;
    /* Discard the settling window; demodulate two windows at the same phase reference. */
    if (e->tick >= e->l_window_ticks) {
      e->sum_s += i*sn; 
      e->sum_c += i*cs;
      e->sum_vs += v*sn; 
      e->sum_vc += v*cs;
      e->n++;
    }

    // IDENT_LD 把正弦加在 vd 上并解调 id；IDENT_LQ 加在 vq 上并解调 iq
    if (e->stage == IDENT_LD) {
      out.vd = e->amplitude * sn; // 正弦注入, amplitude 为 Rs 阶段计算出的幅值
      /* Fade the final Rs voltage into the sine within the settling window. */
      uint32_t ramp_ticks = 8u * e->period;
      if (e->tick < ramp_ticks) { // 前 8 个周期, 逐步将 vd_int 过渡到 out.vd
        float blend = (float)e->tick / (float)ramp_ticks; // 线性插值
        out.vd = e->vd_int + blend * (out.vd - e->vd_int); // 逐步将 vd_int 过渡到 out.vd
      }
    } else out.vq = e->amplitude * sn;

    if (e->n >= e->l_window_ticks) {
      ident_stage_t previous = e->stage;
      finish_l(e, e->l_first > 0.0f);
      if (e->stage != previous) return (ident_output_t){0, 0};
    }
  } else {
    float ramp = FMIN(1.0f, time / 2.0f);
    float target = e->cfg.speed_rad_s * (e->stage == IDENT_SPIN ? ramp : 1.0f); // 目标速度
    float iq_ref = clip(5.0f*e->cfg.current_a*(target-s->speed)/e->cfg.speed_rad_s,
                        e->cfg.current_a);
    float bandwidth = FMIN(_2PI * 200.0f, 0.1f / e->dt);
    float vd, vq, scale = 1.0f;
    e->vd_int += bandwidth*e->result.rs*(-s->id)*e->dt;
    e->vq_int += bandwidth*e->result.rs*(iq_ref-s->iq)*e->dt;
    e->vd_int = clip(e->vd_int, e->cfg.voltage_v);
    e->vq_int = clip(e->vq_int, e->cfg.voltage_v);
    vd = -bandwidth*e->result.ld*s->id + e->vd_int;
    vq = bandwidth*e->result.lq*(iq_ref-s->iq) + e->vq_int;
    magnitude = sqrtf(vd*vd + vq*vq);
    if (magnitude > e->cfg.voltage_v) scale = e->cfg.voltage_v/magnitude;
    out.vd = vd*scale; out.vq = vq*scale;
    /* Back-calculation prevents integrator wind-up at the vector limit. */
    e->vd_int += out.vd-vd; e->vq_int += out.vq-vq;
    /* Quality supervision uses 10 ms means. Instantaneous current/speed/position
     * trips above still run every sample; the PI and flux integral are unfiltered. */
    e->sum_i += s->speed; e->sum_v += scale;
    ++e->dc_tick;
    if (e->dc_tick >= e->dc_period ||
        (e->stage == IDENT_FLUX_SAMPLE && (float)(e->tick+1u)*e->dt >= 1.0f)) {
      float speed = e->sum_i/(float)e->dc_tick;
      float headroom = e->sum_v/(float)e->dc_tick;
      e->sum_i = e->sum_v = 0; e->dc_tick = 0;
      if (e->stage == IDENT_SPIN) {
        if (time >= 3.0f && fabsf(speed-e->cfg.speed_rad_s) < 0.1f*e->cfg.speed_rad_s &&
            headroom >= 0.99f) e->n++; else e->n = 0;
        if ((float)(e->n*e->dc_period)*e->dt >= 0.5f) {
          /* Continuous PI/output across the boundary. The next sample is the
           * first integration interval; this boundary sample is not counted twice. */
          e->stage = IDENT_FLUX_SAMPLE; e->tick = 0; e->n = 0;
          e->first_iq = s->iq; e->flux_num = e->flux_den = 0;
          e->min_speed = e->max_speed = speed;
          return out;
        }
      } else {
        if (headroom < 0.99f) return fail(e, IDENT_FLUX_VOLTAGE);
        if (fabsf(speed-e->cfg.speed_rad_s) > 0.15f*e->cfg.speed_rad_s)
          return fail(e, IDENT_FLUX_UNSTABLE);
        e->min_speed = FMIN(e->min_speed, speed); e->max_speed = FMAX(e->max_speed, speed);
      }
    }
    if (e->stage == IDENT_SPIN) {
      if (time > 8.0f) return fail(e, IDENT_TIMEOUT);
    } else {
      float omega = s->speed*e->pole_pairs;
      e->flux_num += (s->vq-e->result.rs*s->iq-omega*e->result.ld*s->id)*e->dt;
      e->flux_den += omega*e->dt;
      if ((float)(e->tick+1u)*e->dt >= 1.0f) {
        float flux;
        if (e->max_speed-e->min_speed > 0.1f*e->cfg.speed_rad_s)
          return fail(e, IDENT_FLUX_UNSTABLE);
        if (!(e->flux_den > 0)) return fail(e, IDENT_FLUX_RESULT);
        flux = (e->flux_num-e->result.lq*(s->iq-e->first_iq))/e->flux_den;
        if (!range(flux, 0.000001f, 10)) return fail(e, IDENT_FLUX_RESULT);
        e->result.flux = flux; e->result.valid = e->mode == IDENT_ALL ? 3 : 2;
        stage(e, IDENT_DONE); return (ident_output_t){0, 0};
      }
    }
  }
  e->tick++;
  if (!ident_engine_active(e)) return (ident_output_t){0, 0};
  return out;
}
