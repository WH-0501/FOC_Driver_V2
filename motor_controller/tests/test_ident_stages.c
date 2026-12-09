#include "ident_engine.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#define TAU 6.2831853071795864769f
static ident_config_t config(void) { return (ident_config_t){.3f,3,.2f,200,20,1,30}; }
static ident_engine_t start(ident_stage_t stage, float hz) {
  ident_engine_t e;ident_config_t c=config();c.injection_hz=hz;
  ident_result_t seed={1.5f,.0012f,.0018f,0,0};
  assert(ident_engine_start(&e,&c,IDENT_FLUX,.00005f,5,&seed,0));
  /* Isolate downstream stages from Rs admission/convergence, tested separately. */
  e.stage=stage;e.mode=IDENT_RSLS;e.amplitude=.1f;e.vq_int=1.5f;
  e.min_speed=e.max_speed=20;
  return e;
}
static void inductance(void) {
  /* At 20 kHz, 950 Hz rounds to 21 samples/period. Its shortest
   * whole-cycle window >=80 ms is 77*21 samples, not exactly 1600. */
  const struct { float frequency; unsigned period, window; } cases[] = {
    {20,1000,32000}, {173,116,3712}, {400,50,1600}, {950,21,1617}, {1000,20,1600}
  };
  for(unsigned axis=0;axis<2;axis++)for(unsigned f=0;f<sizeof(cases)/sizeof(cases[0]);f++)for(unsigned delayed=0;delayed<2;delayed++) {
    ident_stage_t phase=axis?IDENT_LQ:IDENT_LD;
    ident_engine_t e=start(phase,cases[f].frequency);
    const unsigned window = cases[f].window;
    assert(e.period == cases[f].period && e.l_window_ticks == window);
    float r=e.result.rs, l=f==0?.005f:.002f, omega=TAU/(e.period*e.dt);
    ident_output_t u={0};unsigned samples=0;
    for(unsigned k=0;k<3u*window;k++) {
      float angle=TAU*((float)k-(delayed?.65f:0))/(float)e.period;
      float current=.03f*sinf(angle-atan2f(omega*l,r))+.02f*sinf(5*angle)+.04f;
      float voltage=.03f*hypotf(r,omega*l)*sinf(angle);
      ident_sample_t s={0};s.phase_peak=fabsf(current);
      if(axis){s.iq=current;s.vq=voltage;}else{s.id=current;s.vd=voltage;}
      u=ident_engine_step(&e,&s);samples++;
      if(k+1==window) assert(e.stage==phase && e.n==0 && e.tick==window);
      if(k==window) assert(e.stage==phase && e.n==1);
      if(k+1==2u*window) {
        assert(e.stage==phase && e.n==0 && e.tick==k+1);
        assert(axis?u.vq!=0:u.vd!=0); /* no zero pulse between the two windows */
      }
      if(!ident_engine_active(&e)||e.stage!=phase)break;
    }
    assert(samples==3u*window && e.error==IDENT_OK);
    assert(fabsf((axis?e.result.lq:e.result.ld)-l)<.002f*l);
    assert(e.stage==(axis?IDENT_DONE:IDENT_LQ));
    assert(u.vd==0 && u.vq==0 && e.tick==0 && e.n==0);
    assert(e.result.valid==(axis?1:0));
  }
  for(unsigned fault=0;fault<4;fault++) {
    ident_engine_t e=start(IDENT_LD,200);ident_output_t u={0};
    for(unsigned k=0;k<96*e.period && ident_engine_active(&e);k++) {
      float omega=TAU/(e.period*e.dt),l=fault==2?.000001f:.002f;
      if(fault==3 && k>=64*e.period)l*=2;
      float a=TAU*k/(float)e.period;
      ident_sample_t s={0};
      s.id=fault==0?0:.03f*sinf(a-atan2f(omega*l,1.5f));
      s.vd=fault==1?0:.03f*hypotf(1.5f,omega*l)*sinf(a);
      u=ident_engine_step(&e,&s);
    }
    ident_error_t expected=fault<2?IDENT_L_SIGNAL:fault==2?IDENT_L_REACTIVE:IDENT_L_UNSTABLE;
    assert(e.stage==IDENT_FAILED && e.error==expected && e.diagnostic.failed_stage==IDENT_LD);
    assert(!e.result.valid && u.vd==0 && u.vq==0);
  }
}
static void high_frequency_lq(void) {
  const float rs = 3.76015f, lq = 0.00075f;
  const unsigned window = 1600u; /* 80 cycles at 1000 Hz and 20 kHz sampling. */
  for (unsigned drift = 0; drift < 2u; drift++) {
    ident_engine_t e = start(IDENT_LQ, 1000.0f);
    e.result.rs = rs;
    e.amplitude = 0.2f;
    const float omega = TAU*1000.0f;
    unsigned tick = 0;
    while (tick < 3u*window && e.stage == IDENT_LQ) {
      const float time = tick*e.dt;
      const float angle = TAU*(tick%20u)/20.0f;
      const float reactive = omega*(drift && tick>=2u*window ? 1.5f*lq : lq);
      /* A fixed-L motor with low-frequency amplitude ripple is not a change
       * in inductance. Both 80 ms windows span one full ripple period. */
      const float amplitude = drift ? 1.0f : 1.0f+0.06f*sinf(TAU*12.5f*(time-0.064f));
      ident_sample_t sample = {0};
      sample.vq = e.amplitude*sinf(angle);
      sample.iq = amplitude*e.amplitude/hypotf(rs,reactive)*sinf(angle-atan2f(reactive,rs));
      sample.phase_peak = fabsf(sample.iq);
      (void)ident_engine_step(&e,&sample);
      tick++;
    }
    assert(tick==3u*window);
    if (drift) {
      assert(e.stage==IDENT_FAILED && e.error==IDENT_L_UNSTABLE && !e.result.valid);
      assert(e.diagnostic.failed_stage==IDENT_LQ);
    } else {
      assert(e.stage==IDENT_DONE && e.error==IDENT_OK && e.result.valid==1);
      assert(fabsf(e.result.lq-lq) < .002f*lq);
    }
  }
}
static void ld_window_sensitivity(void) {
  const float rs = 3.76015f, ld = 0.00075f;
  for (unsigned frequency = 200; frequency <= 400; frequency += 200) {
    ident_engine_t e = start(IDENT_LD, (float)frequency);
    e.result.rs = rs;
    float x = TAU*ld/(e.period*e.dt);
    float current = 0.2f/hypotf(rs,x);
    float lag = atan2f(x,rs);
    for (unsigned tick = 0; e.stage == IDENT_LD; tick++) {
      float angle = TAU*(tick % e.period)/(float)e.period;
      /* A 1% fundamental current change in only the second window. */
      float gain = tick >= 64u*e.period ? 1.01f : 1.0f;
      ident_sample_t sample = {0};
      sample.id = gain*current*sinf(angle-lag);
      sample.vd = 0.2f*sinf(angle);
      ident_engine_step(&e, &sample);
      assert(tick < 96u*e.period);
    }
    if (frequency == 200u) {
      assert(e.stage == IDENT_FAILED && e.error == IDENT_L_UNSTABLE);
    } else {
      assert(e.stage == IDENT_LQ && e.error == IDENT_OK);
      assert(fabsf(e.result.ld-ld) < 0.03f*ld);
    }
    assert(e.result.valid == 0);
  }
}
static void ld_transition(void) {
  ident_engine_t e = start(IDENT_LD, 200);
  ident_sample_t sample = {0};
  e.vd_int = 1.165f;
  unsigned ramp_ticks = 8u*e.period;
  for (unsigned tick = 0; tick <= ramp_ticks+1u; tick++) {
    ident_output_t u = ident_engine_step(&e, &sample);
    float sine = e.amplitude*sinf(TAU*(tick % e.period)/(float)e.period);
    float blend = fminf((float)tick/(float)ramp_ticks,1.0f);
    assert(fabsf(u.vd-((1.0f-blend)*e.vd_int+blend*sine)) < .0001f);
    assert(u.vq == 0 && e.n == 0 && e.stage == IDENT_LD);
  }
  const float count_rad = TAU/8192.0f;
  const float speed_period = 5.0f*e.dt;
  const float alpha = speed_period/(speed_period+1.0f/(TAU*300.0f));
  sample.position = 2.0f*count_rad;
  for (unsigned tick = 0; tick < 25u; tick++) {
    if (tick % 5u == 0) {
      float raw_speed = tick == 0 ? 2.0f*count_rad/speed_period : 0.0f;
      sample.speed += alpha*(raw_speed-sample.speed);
    }
    ident_engine_step(&e, &sample);
    assert(e.stage == IDENT_LD);
  }
  /* Two over-limit intervals separated by an in-limit sample do not add up. */
  for (unsigned attempt = 0; attempt < 2u; attempt++) {
    sample.speed = 1.291244f;
    for (unsigned tick = 0; tick < 39u; tick++) {
      ident_engine_step(&e, &sample);
      assert(e.stage == IDENT_LD);
    }
    if (!attempt) {
      sample.speed = 0;
      ident_engine_step(&e, &sample);
    }
  }
  ident_output_t u = ident_engine_step(&e, &sample);
  assert(e.error == IDENT_MOTION && e.diagnostic.motion_kind == IDENT_MOTION_STATIC_SPEED);
  assert(e.diagnostic.motion_value == sample.speed);
  assert(u.vd == 0 && u.vq == 0);
}
static void flux(void) {
  ident_engine_t e=start(IDENT_SPIN,200);e.mode=IDENT_FLUX;e.tick=60000;
  ident_output_t u={0};ident_sample_t s={0};unsigned ticks=0;
  while(e.stage==IDENT_SPIN && ticks<12000) {
    s.speed=20+(ticks%1000==0?2.5f:0);s.vq=1.5f;
    u=ident_engine_step(&e,&s);ticks++;
  }
  assert(e.stage==IDENT_FLUX_SAMPLE && ticks==10000);
  assert(e.tick==0 && e.flux_num==0 && e.flux_den==0 && e.first_iq==s.iq);
  assert(u.vq>.5f && e.vq_int>.5f); /* PI and output continuity, no transition kick */
  unsigned begin=e.total;
  for(unsigned k=0;k<21000 && ident_engine_active(&e);k++) {
    s.speed=20+(k%1000==0?2.5f:0);s.vq=1.5f;
    u=ident_engine_step(&e,&s);
  }
  assert(e.stage==IDENT_DONE && e.total-begin==20000 && e.result.valid==2);
  assert(fabsf(e.result.flux-.015f)<.00003f && u.vd==0 && u.vq==0);
  for(unsigned fault=0;fault<6;fault++) {
    e=start(IDENT_FLUX_SAMPLE,200);e.mode=IDENT_FLUX;
    if(fault==1){e.cfg.voltage_v=.5f;e.vq_int=.5f;e.first_iq=-.3f;}
    if(fault==0)e.first_iq=-.3f;
    unsigned k;
    for(k=0;k<21000 && ident_engine_active(&e);k++) {
      s=(ident_sample_t){0};s.speed=20;s.vq=1.5f;
      if(fault==0){s.speed=24;s.iq=-.3f;}
      if(fault==1)s.iq=-.3f;
      if(fault==2)s.vq=-1.5f;
      if(fault==3){s.speed=20+1.5f*sinf(TAU*3*k*e.dt);s.iq=1.5f*(20-s.speed)/20;}
      if(fault==4)s.phase_peak=1;
      if(fault==5)s.speed=31;
      u=ident_engine_step(&e,&s);
    }
    const ident_error_t errors[]={IDENT_FLUX_UNSTABLE,IDENT_FLUX_VOLTAGE,IDENT_FLUX_RESULT,
      IDENT_FLUX_UNSTABLE,IDENT_CURRENT,IDENT_MOTION};
    assert(e.stage==IDENT_FAILED && e.error==errors[fault] && !e.result.valid);
    assert(e.diagnostic.failed_stage==IDENT_FLUX_SAMPLE && u.vd==0 && u.vq==0);
    if(fault>=4)assert(k==1); /* never average away hard protections */
  }
  /* One clipped control sample does not invalidate an otherwise steady window. */
  e=start(IDENT_FLUX_SAMPLE,200);e.mode=IDENT_FLUX;
  for(unsigned k=0;k<20000 && ident_engine_active(&e);k++) {
    s=(ident_sample_t){0};s.speed=20;s.iq=k==100?-.8f:0;s.vq=1.5f+1.5f*s.iq;
    u=ident_engine_step(&e,&s);
  }
  assert(e.stage==IDENT_DONE && fabsf(e.result.flux-.015f)<.00003f);
  /* Finite current ramp: include Lq * (Iq_end-Iq_start), exactly one second. */
  e=start(IDENT_FLUX_SAMPLE,200);e.mode=IDENT_FLUX;e.result.lq=.2f;
  for(unsigned k=0;k<20000 && ident_engine_active(&e);k++) {
    s=(ident_sample_t){0};s.speed=20;s.iq=.001f*(k+1)*e.dt;
    s.vq=1.5f*s.iq+.2f*.001f+100*.002f;
    u=ident_engine_step(&e,&s);
  }
  assert(e.stage==IDENT_DONE && e.total==20000 && fabsf(e.result.flux-.002f)<.000001f);
}
static void abort_all_stages(void) {
  for(int phase=IDENT_RS_LOW;phase<=IDENT_FLUX_SAMPLE;phase++) {
    ident_engine_t e=start((ident_stage_t)phase,200);ident_sample_t s={0};
    ident_engine_abort(&e,IDENT_OK);ident_output_t u=ident_engine_step(&e,&s);
    assert(e.stage==IDENT_CANCELLED && e.diagnostic.failed_stage==phase && !e.result.valid && u.vd==0 && u.vq==0);
    e=start((ident_stage_t)phase,200);s.id=NAN;u=ident_engine_step(&e,&s);
    assert(e.stage==IDENT_FAILED && e.error==IDENT_NONFINITE && e.diagnostic.failed_stage==phase && !e.result.valid && u.vd==0 && u.vq==0);
  }
}
int main(void) {
  abort_all_stages();
  inductance();high_frequency_lq();ld_window_sensitivity();ld_transition();flux();
  puts("PASS Ld/Lq transition, encoder speed spike and sustained motion, integer windows and rejection; flux continuity, saturation, integral endpoint and instantaneous trips");
  return 0;
}
