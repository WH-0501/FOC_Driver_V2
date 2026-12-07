#include "ident_engine.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
static ident_config_t config(void) {
  ident_config_t c = {0.3f, 3.0f, 0.2f, 200.0f, 20.0f, 1.0f, 30.0f}; return c;
}
static int close_to(float x, float y, float relative) { return fabsf(x-y)<relative*y; }
static void simulate(float r, float ld, float lq, float flux, ident_mode_t mode, float delay, float ripple, float speed_spike) {
  ident_engine_t e;
  ident_config_t c = config();
  ident_result_t seed = {r,ld,lq,0,0};
  ident_sample_t s = {0};
  ident_output_t u = {0}, previous = {0};
  float id=0,iq=0,w=0,pos=0;
  const float dt=0.00005f;
  assert(ident_engine_start(&e,&c,mode,dt,5,&seed,0));
  for (unsigned k=0;k<600001 && ident_engine_active(&e);k++) {
    /* Independent continuous dq plant integrated at 500 kHz, with a fractional
     * PWM update delay, saliency, mechanical inertia and viscous load. */
    for (unsigned j=0;j<25;j++) {
      float h=dt/25, we=5*w;
      ident_output_t applied = (j < (unsigned)(25*delay)) ? previous : u;
      float did=(applied.vd-r*id+we*lq*iq)/ld;
      float diq=(applied.vq-r*iq-we*(flux+ld*id))/lq;
      float dw=(7.5f*(flux*iq+(ld-lq)*id*iq)-0.0002f*w)/0.0003f;
      id+=did*h; iq+=diq*h; w+=dw*h; pos+=w*h;
    }
    s.id=id+ripple*sinf(6.2831853f*1000*k*dt);
    if(ripple>0)s.id=roundf(s.id/0.002246f)*0.002246f; /* board-scale ADC quantization */
    s.iq=iq; s.speed=w+(e.stage>=IDENT_SPIN && k%1000==0?speed_spike:0); s.position=pos;
    s.phase_peak=sqrtf(id*id+iq*iq); s.vd=u.vd; s.vq=u.vq;
    ident_stage_t phase = e.stage;
    previous=u; u=ident_engine_step(&e,&s);
    if (phase == IDENT_RS_HIGH && e.stage == IDENT_LD) {
      assert(fabsf(u.vd-previous.vd) < .01f && u.vd > 0 && u.vq == 0);
      assert(u.vd == e.vd_int);
    }
  }
  printf("mode=%d stage=%d error=%d R=%g Ld=%g Lq=%g flux=%g\n",mode,e.stage,e.error,
          e.result.rs,e.result.ld,e.result.lq,e.result.flux);
  fflush(stdout);
  assert(e.stage==IDENT_DONE && e.error==IDENT_OK);
  if (mode != IDENT_FLUX) {
    assert(close_to(e.result.rs,r,0.03f));
    assert(close_to(e.result.ld,ld,0.06f)); assert(close_to(e.result.lq,lq,0.06f));
  }
  if (mode != IDENT_RSLS) assert(close_to(e.result.flux,flux,0.04f));
  assert(e.result.valid==(mode==IDENT_ALL?3:mode==IDENT_FLUX?2:1));
  assert(u.vd==0 && u.vq==0);
}
static void guards(void) {
  ident_engine_t e; ident_config_t c=config(); ident_sample_t s={0}; ident_output_t u;
  assert(!ident_engine_start(&e,&c,IDENT_FLUX,0.00005f,5,0,0));
  c.current_a=NAN; assert(!ident_engine_start(&e,&c,IDENT_RSLS,0.00005f,5,0,0)); c=config();
  c.injection_hz=20000; assert(!ident_engine_start(&e,&c,IDENT_RSLS,0.00005f,5,0,0)); c=config();
  assert(ident_engine_start(&e,&c,IDENT_RSLS,0.00005f,5,0,0));
  s.id=NAN; u=ident_engine_step(&e,&s); assert(e.error==IDENT_NONFINITE && u.vd==0);
  s.id=0; assert(ident_engine_start(&e,&c,IDENT_RSLS,0.00005f,5,0,0));
  s.phase_peak=1; u=ident_engine_step(&e,&s); assert(e.error==IDENT_CURRENT && u.vq==0);
  s.phase_peak=0; s.position=0.03f;
  assert(ident_engine_start(&e,&c,IDENT_RSLS,0.00005f,5,0,0));
  ident_engine_step(&e,&s); assert(e.error==IDENT_MOTION);
  s.position=0;
  assert(ident_engine_start(&e,&c,IDENT_RSLS,0.00005f,5,0,0));
  for(unsigned i=0;i<80000 && ident_engine_active(&e);i++) ident_engine_step(&e,&s);
  assert(e.stage==IDENT_FAILED && e.error==IDENT_RS_CURRENT && e.result.valid==0);
  assert(ident_engine_start(&e,&c,IDENT_ALL,0.00005f,5,0,0));
  ident_engine_abort(&e,IDENT_OK); assert(e.stage==IDENT_CANCELLED && e.result.valid==0);
  u=ident_engine_step(&e,&s); assert(u.vd==0 && u.vq==0);
  /* A locked rotor must never produce a flux result. */
  ident_result_t seed={1.5f,0.0012f,0.0018f,0,0};
  assert(ident_engine_start(&e,&c,IDENT_FLUX,0.00005f,5,&seed,0));
  for(unsigned i=0;i<200000 && ident_engine_active(&e);i++) ident_engine_step(&e,&s);
  assert(e.error==IDENT_TIMEOUT && e.result.valid==0);
}
static void rs_quality(void) {
  const float dt=.00005f;
  for(unsigned test=0;test<3;test++) {
    ident_engine_t e;ident_config_t c=config();ident_sample_t s={0};ident_output_t u={0};float id=0;
    assert(ident_engine_start(&e,&c,IDENT_RSLS,dt,5,0,0));
    for(unsigned k=0;k<80000 && e.stage==IDENT_RS_LOW;k++) {
      id=u.vd/18+(id-u.vd/18)*expf(-18*dt/.0012f);
      s.id=test==0?id:test==1?0:.15f+(k/2000%2?.03f:-.03f);
      s.vd=u.vd;s.phase_peak=fabsf(s.id);u=ident_engine_step(&e,&s);
    }
    if(test==0) {
      assert(e.stage==IDENT_RS_HIGH && e.total*dt>1.1f && e.total*dt<1.5f);
      assert(e.diagnostic.current_a>.14f && e.diagnostic.voltage_v>2.5f);
    } else {
      assert(e.stage==IDENT_FAILED && e.diagnostic.failed_stage==IDENT_RS_LOW && !e.result.valid);
      assert(e.total*dt>=2.99f && e.total*dt<3.21f && u.vd==0 && u.vq==0);
      assert(e.error==(test==1?IDENT_RS_CURRENT:IDENT_RS_UNSTABLE));
      if(test==1) assert(e.diagnostic.current_a==0 && e.diagnostic.voltage_v>2.99f);
      else assert(e.diagnostic.spread_a>.02f);
    }
  }
}
int main(void) {
  rs_quality();
  simulate(1.5f,.0012f,.0018f,.015f,IDENT_ALL,0,.03f,0);
  simulate(1.5f,.0012f,.0018f,.015f,IDENT_ALL,.4f,.01f,2.5f);
  guards();
  simulate(1.5f,0.0012f,0.0018f,0.015f,IDENT_ALL,0,0,0);
  simulate(0.3f,0.0003f,0.0005f,0.01f,IDENT_RSLS,0.4f,0,0);
  simulate(1.5f,0.0012f,0.0018f,0.015f,IDENT_FLUX,0.4f,0,0);
  puts("PASS identification numerical model and guards"); return 0;
}
