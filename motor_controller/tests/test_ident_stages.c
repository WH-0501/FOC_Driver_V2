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
  const float frequencies[]={20,173,1000};
  for(unsigned axis=0;axis<2;axis++)for(unsigned f=0;f<3;f++)for(unsigned delayed=0;delayed<2;delayed++) {
    ident_stage_t phase=axis?IDENT_LQ:IDENT_LD;
    ident_engine_t e=start(phase,frequencies[f]);
    float r=e.result.rs, l=f==0?.005f:.002f, omega=TAU/(e.period*e.dt);
    ident_output_t u={0};unsigned samples=0;
    for(unsigned k=0;k<96*e.period;k++) {
      float angle=TAU*((float)k-(delayed?.65f:0))/(float)e.period;
      float current=.03f*sinf(angle-atan2f(omega*l,r))+.02f*sinf(5*angle)+.04f;
      float voltage=.03f*hypotf(r,omega*l)*sinf(angle);
      ident_sample_t s={0};s.phase_peak=fabsf(current);
      if(axis){s.iq=current;s.vq=voltage;}else{s.id=current;s.vd=voltage;}
      u=ident_engine_step(&e,&s);samples++;
      if(k+1==64*e.period) {
        assert(e.stage==phase && e.n==0 && e.tick==k+1);
        assert(axis?u.vq!=0:u.vd!=0); /* no zero pulse between the two windows */
      }
      if(!ident_engine_active(&e)||e.stage!=phase)break;
    }
    assert(samples==96*e.period && e.error==IDENT_OK);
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
  inductance();flux();
  puts("PASS Ld/Lq integer windows, delay/noise/DC rejection, weak/reactive/drift failures; flux boundary/PI continuity, speed spikes, saturation, integral endpoint and instantaneous trips");
  return 0;
}
