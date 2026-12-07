#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "motor.h"
#include "mc_interface.h"
#include "foc_fsm.h"
#include "foc_fault.h"
#include "foc_sense.h"
#include "common.h"
#include "identification/foc_identification.h"
void mc_kth71_cal_service(void) {}
#define CURRENT_SENSE_PHASE_POLARITY (-1.0f)
static motor_handle_t motor;
static motor_runtime_t runtime;
static unsigned mask, armed, writes, now, normal_calls;
static bool isr, stuck, arm_fail, fail_voltage, jitter, broken_delay, protect_fault;
static int sign=1, poles=5;
static bool hfi_model, flat_hfi;
static float hid, hiq, hpeak;
static float physical, field, zero;
static void (*during_arm)(void);
static void (*after_arm)(void);
motor_handle_t *motor_get_handler(void) { return &motor; }
motor_runtime_t *motor_runtime(motor_handle_t *m) { return m==&motor?&runtime:NULL; }
uint32_t __get_PRIMASK(void) { return mask; }
void __disable_irq(void) { mask=1; }
void __set_PRIMASK(uint32_t x) { mask=x; }
void __DMB(void) { }
uint32_t board_time_us(void) { return now & 65535u; }
void delay_ms(uint32_t n) { assert(!isr); now+=n*(broken_delay?1u:1000u); }
void motor_arm(motor_handle_t *m) {
  assert(!isr && !mask);
  if (during_arm) during_arm();
  armed=!arm_fail; m->out.pwm_enable=armed;
  if (after_arm) after_arm();
}
void motor_disarm(motor_handle_t *m) {
  cal_alignment_result_t r;
  if (cal_alignment_active(m)) assert(!cal_alignment_result(&r));
  armed=0; m->out.pwm_enable=0;runtime.run_enable=MOTOR_RUN_OFF;
  foc_fsm_on_disarm(m);
}
void motor_shutdown(motor_handle_t *m) { motor_disarm(m); }
bool motor_is_armed(const motor_handle_t *m) { (void)m;return armed!=0; }
void motor_fault_raise(motor_handle_t *m,fault_t f) { m->fault.latched|=f; }
int motor_fault_is_latched(const motor_handle_t *m) { return m->fault.latched!=0; }
typedef struct { int unused; } gate_driver_t;
static const gate_driver_t *motor_gate(motor_handle_t *m) { (void)m;static gate_driver_t gate;return &gate; }
static bool gate_driver_read_fault(const gate_driver_t *g) { (void)g;return protect_fault; }
static void board_get_vbus_and_temp(motor_handle_t *m) { (void)m; }
bool motor_fault_check_shaft_speed(motor_handle_t *m) { (void)m;return false; }
#include "alignment_protection.inc"
error_t foc_pid_clear(pid_state_t *p) { memset(p,0,sizeof(*p));return ERR_NONE; }
bool mc_kth71_cal_active(void) { return false; }
void foc_ident_on_disarm(motor_handle_t *m) {(void)m;}
void foc_ident_status(foc_ident_status_t *s) {memset(s,0,sizeof(*s));}
bool foc_ident_active(const motor_handle_t *m) { (void)m;return false; }
error_t foc_ident_prepare(motor_handle_t *m,ident_mode_t mode,const ident_config_t *c,bool use_existing_alignment) {
  (void)use_existing_alignment;
  (void)m;(void)mode;(void)c;return ERR_NOT_IMPL;
}
bool foc_ident_begin(motor_handle_t *m) { (void)m;return false; }
bool foc_ident_run_isr(motor_handle_t *m) { (void)m;assert(0);return false; }
void foc_run_running(motor_handle_t *m,bool outer,uint32_t start) {
  (void)m;(void)outer;(void)start;assert(isr && armed);normal_calls++;
}
void foc_voltage(motor_handle_t *m,float uq,float ud,float theta) {
  assert(isr && armed && !m->fault.latched);writes++;
  if(fail_voltage) {motor_fault_raise(m,FAULT_PARAM);motor_disarm(m);return;}
  if (hfi_model) {
    float axis=theta-physical*poles, vd=ud*cosf(axis), vq=ud*sinf(axis);
    for(unsigned k=0;k<8;k++) {
      hid += 0.00000625f*(vd-hid)/0.001f;
      hiq += 0.00000625f*(vq-hiq)/(flat_hfi?0.001f:0.002f);
    }
    float rotor=physical*poles;
    m->state.i_alpha=hid*cosf(rotor)-hiq*sinf(rotor);
    m->state.i_beta=hid*sinf(rotor)+hiq*cosf(rotor);
    hpeak=fmaxf(hpeak,fabsf(ud));
    return;
  }
  if(!stuck && (ud!=0 || uq!=0)) {
    float target=theta+atan2f(uq,ud);
    physical+=(angle_normalize(target-field+_PI)-_PI)/(float)poles;
    field=target;
  }
}
void foc_sense_poll_vbus(motor_handle_t *m) { (void)m; }
void foc_sense_update(motor_handle_t *m) {
  float noise=jitter?((now/50&1)?0.0001f:-0.0001f):0;
  m->state.shaft.angle_rad=angle_normalize((sign*physical+zero+noise)*m->config.param.direction);
  m->state.theta_elec_rad=angle_normalize(m->state.shaft.angle_rad*m->config.param.pole_pairs-m->config.param.theta_elec_offset_rad);
  m->state.i_q=m->state.i_d=-0.388f*sign*m->config.param.direction;
}
#include "alignment_impl.inc"
#include "mc_requests.inc"
static void control_tick(void) {
  now+=50;hfi_model=job.result.method==CAL_ELEC_ALIGN_HFI && (job.phase==P_PREPARED || job.phase==P_HFI);isr=true;foc_sense_update(&motor);foc_fsm_loop(&motor,true,now);isr=false;
}
static void tick(void) { control_tick();motor_fault_protect(&motor); }
static void stop(void) {
  unsigned irq=__get_PRIMASK();__disable_irq();
  motor_disarm(&motor);foc_fsm_next_state(&motor,motor.fault.latched?STATE_FAULT:STATE_IDLE);
  __set_PRIMASK(irq);
}
static void reset(void) {
  motor_disarm(&motor);memset(&motor,0,sizeof(motor));memset(&runtime,0,sizeof(runtime));
  memset(&job,0,sizeof(job));
  mask=armed=writes=normal_calls=0;now=65500;isr=stuck=arm_fail=fail_voltage=jitter=false;
  broken_delay=protect_fault=false;hfi_model=flat_hfi=false;hid=hiq=hpeak=0;
  during_arm=after_arm=NULL;physical=field=0;zero=.7f;sign=1;poles=5;
  motor.config.param.pole_pairs=5;motor.config.param.direction=1;
  motor.config.param.theta_elec_offset_rad=1.23f;motor.current_offset_cal_done=true;
  motor.state.vbus_filtered=24;motor.config.limits.vd_limit=5;motor.config.limits.id_limit=3;motor.config.limits.sw_ocp=3;
  s_calibration_reply.notify=NULL;
  foc_fsm_init(&motor);
}
static cal_alignment_result_t result(void) {
  cal_alignment_result_t r;assert(cal_alignment_result(&r));assert(!mask);return r;
}
static void run(void) {
  for(unsigned i=0;i<620000 && cal_alignment_active(&motor);i++) tick();
  assert(!cal_alignment_active(&motor) && !armed);tick();assert(!normal_calls);
}
static void waking(void) {
  for(unsigned i=0;i<200;i++) tick();
  assert(!writes && cal_alignment_active(&motor));
}
static void cancel_waking(void) { waking();stop(); }
static void fault_waking(void) { waking();motor_fault_raise(&motor,FAULT_GATE_DRIVER);foc_on_fault_latched(&motor); }
static unsigned reports,settled;
static cal_verify_result_t verify_run(void) {
  cal_verify_result_t result;
  for(unsigned i=0;i<620000 && cal_alignment_active(&motor);i++) {
    cal_verify_sample_t sample;
    tick();
    if (cal_verification_sample(&sample, true)) {
      assert(!isr && sample.sequence==reports++);
      if(sample.settled)settled++;
      assert(sample.elapsed_ms<15000);
    }
  }
  assert(!armed && cal_verification_result(&result));tick();assert(!normal_calls);
  return result;
}
static void verification(void) {
  cal_verify_result_t v;float offset;
  reset();assert(mc_start_electrical_alignment(0)==ERR_NONE);run();
  offset=motor.config.param.theta_elec_offset_rad;reports=settled=0;
  assert(mc_start_electrical_verification()==ERR_NONE);v=verify_run();
  assert(v.error==ERR_NONE && v.samples==reports && reports>100 && settled==9 && v.max_error<.002f);
  assert(motor.config.param.theta_elec_offset_rad==offset && motor.config.param.electrical_align_valid);
  for(unsigned bad=0;bad<3;bad++) {
    motor.config.param.theta_elec_offset_rad=angle_normalize(offset+(bad==0?.7f:0));
    motor.config.param.direction=bad==1?-1:1;poles=bad==2?7:5;reports=settled=0;
    assert(mc_start_electrical_verification()==ERR_NONE);v=verify_run();assert(v.error==ERR_ALIGIN_FAILED);
  }
  reset();assert(mc_start_electrical_verification()==ERR_NONE);
  for(unsigned i=0;i<3000 && armed;i++)tick();
  cal_verify_sample_t sample;assert(cal_verification_sample(&sample, true));
  assert(cal_verification_result(&v) && v.error==ERR_COMM && !armed);
  reset();during_arm=cancel_waking;assert(mc_start_electrical_verification()==ERR_STATE);
  assert(cal_verification_result(&v) && v.error==ERR_CANCELLED);
  reset();during_arm=fault_waking;assert(mc_start_electrical_verification()==ERR_FAULT_LATCHED);
  assert(cal_verification_result(&v) && v.error==ERR_FAULT_LATCHED);
  for(unsigned n=0;n<8;n++) {
    reset();assert(mc_start_electrical_verification()==ERR_NONE);
    for(unsigned i=0;i<n*25000;i++){tick();cal_verification_sample(&sample, true);}
    stop();unsigned count=writes;tick();cal_verification_sample(&sample, true);
    assert(cal_verification_result(&v) && v.error==ERR_CANCELLED && writes==count && !armed);
  }
  reset();armed=true;assert(mc_start_electrical_verification()==ERR_STATE);assert(armed);
  reset();motor.current_offset_cal_done=false;assert(mc_start_electrical_verification()==ERR_OFFSET_CAL);
  puts("PASS asynchronous verification: 9 settled points, wrong calibration, mailbox backpressure, stop at 8 stages, wake cancellation/fault, unchanged parameters and no foreground PWM");
}
static void foreground_overcurrent(void) {
  reset();motor.config.param.electrical_align_valid=true;motor.config.limits.sw_ocp=1.5f;
  assert(mc_start_electrical_alignment(CAL_ELEC_ALIGN_UD)==ERR_NONE);
  motor.state.phase_current.ampere[0]=1.49f;tick();assert(armed && !motor.fault.latched);
  motor.state.phase_current.ampere[1]=-1.51f;tick();
  assert(!armed && motor.fsm==STATE_FAULT && (motor.fault.latched&FAULT_SW_OVERCURRENT));
  assert(result().error==ERR_FAULT_LATCHED && motor.config.param.electrical_align_valid);
  assert(motor.config.param.theta_elec_offset_rad==1.23f);
  cal_alignment_diagnostic_t d=result().diagnostic;
  assert(d.valid && d.samples==2 && d.over_count==1 && d.max_run==1);
  assert(d.threshold==1.5f && d.current[0]==1.49f && d.current[1]==-1.51f);
  assert(d.peak_phase==P_FIRST && d.end_phase==P_FIRST && d.fault==FAULT_SW_OVERCURRENT);
  unsigned before=writes;tick();tick();assert(writes==before && result().error==ERR_FAULT_LATCHED);
}
static void current_diagnostic(void) {
  reset();motor.config.limits.sw_ocp=1.5f;
  assert(mc_start_electrical_alignment(0)==ERR_NONE);
  for(unsigned k=0;k<3;k++) {
    motor.state.phase_current.adc_raw[k]=(uint16_t)(1800+10*k);
    motor.state.phase_current.adc_offset[k]=(uint16_t)(2048+k);
  }
  /* Model a foreground poll every few control samples. Recording must never
   * trip/alter PWM itself; the unchanged protection decides when to stop. */
  motor.state.phase_current.ampere[0]=1.6f;
  control_tick();control_tick();
  motor.state.phase_current.ampere[0]=1.4f;control_tick();
  motor.state.phase_current.ampere[0]=1.7f;
  control_tick();control_tick();control_tick();assert(armed && !motor.fault.latched);
  motor_fault_protect(&motor);
  cal_alignment_diagnostic_t d=result().diagnostic;
  assert(d.samples==6 && d.over_count==5 && d.max_run==3 && d.peak_us==200);
  assert(d.current[0]==1.7f && d.raw[1]==1810 && d.offset[2]==2050);
  assert(d.fault==FAULT_SW_OVERCURRENT && !armed);
  motor.fault.latched=0;memset(&motor.state.phase_current,0,sizeof(motor.state.phase_current));
  tick();cal_alignment_diagnostic_t frozen=result().diagnostic;
  assert(memcmp(&d,&frozen,sizeof(d))==0);
  motor.fsm=STATE_IDLE;
  assert(mc_start_electrical_alignment(0)==ERR_NONE);tick();stop();
  d=result().diagnostic;assert(d.valid && d.samples==1 && !d.over_count && !d.max_run && !d.fault);
  reset();assert(mc_start_electrical_alignment(0)==ERR_NONE);
  job.result.diagnostic.over_count=job.over_run=UINT16_MAX;
  motor.state.phase_current.ampere[0]=4;control_tick();stop();
  d=result().diagnostic;assert(d.over_count==UINT16_MAX && d.max_run==UINT16_MAX);
  puts("PASS passive alignment current evidence: peak/ADC pair, persistence, no trip side effects, saturation, immutable stop result and fresh restart");
}
static bool accept_event;
static unsigned event_attempts, completions, samples_delivered;
static mc_calibration_event_t last_event;
static bool receive_event(const mc_calibration_event_t *event,uint16_t tag) {
  assert(!mask && !isr && tag==0xcafe);
  ++event_attempts;
  assert(mc_start_electrical_alignment(CAL_ELEC_ALIGN_UD)==ERR_CALIBRATING);
  assert(mc_start_calibration(MC_CAL_SEQUENCE)==ERR_CALIBRATING);
  if(!accept_event)return false;
  if(event->sample)++samples_delivered;
  else {assert(!armed && !cal_alignment_active(&motor));++completions;}
  last_event=*event;return true;
}
static void notify_reset(void) {
  reset();accept_event=false;event_attempts=completions=samples_delivered=0;
  memset(&last_event,0,sizeof(last_event));
}
static void service_during_cancelled_wake(void) {
  stop();mc_poll();assert(!event_attempts);
}
static void notifications(void) {
  mc_calibration_request_t r={MC_CAL_ELECTRICAL_ALIGN,CAL_ELEC_ALIGN_UD,NULL, false};
  notify_reset();assert(mc_request_calibration(&r,receive_event,0xcafe)==ERR_NONE);
  run();assert(!event_attempts && !armed && result().error==ERR_NONE);
  for(unsigned i=0;i<3;++i)mc_poll();
  assert(event_attempts==3 && !completions);
  float offset=result().offset_rad;
  stop();motor_shutdown(&motor);foc_fsm_next_state(&motor,STATE_IDLE);tick();
  assert(result().offset_rad==offset && result().error==ERR_NONE);
  accept_event=true;mc_poll();
  assert(completions==1 && last_event.data.alignment.error==ERR_NONE);
  for(unsigned i=0;i<3;++i)mc_poll();
  assert(completions==1 && event_attempts==4);
  assert(mc_start_electrical_alignment(CAL_ELEC_ALIGN_UD)==ERR_NONE);stop();
  mc_poll();assert(completions==1); /* No receiver: no unsolicited delivery. */

  notify_reset();during_arm=service_during_cancelled_wake;
  assert(mc_request_calibration(&r,receive_event,0xcafe)==ERR_STATE);
  mc_poll();assert(!event_attempts&&!armed);
  during_arm=NULL;assert(mc_request_calibration(&r,receive_event,0xcafe)==ERR_NONE);
  tick();motor_fault_raise(&motor,FAULT_GATE_DRIVER);foc_on_fault_latched(&motor);
  motor.fault.latched=0;foc_fsm_next_state(&motor,STATE_IDLE);tick();
  assert(mc_start_electrical_verification()==ERR_CALIBRATING);
  accept_event=true;mc_poll();
  assert(completions==1 && last_event.data.alignment.error==ERR_FAULT_LATCHED);

  /* The actual verification mailbox is not consumed by a refusing receiver. */
  notify_reset();r.type=MC_CAL_ELECTRICAL_VERIFY;
  assert(mc_request_calibration(&r,receive_event,0xcafe)==ERR_NONE);
  for(unsigned i=0;i<2000 && !verify.pending;++i)tick();
  assert(verify.pending);uint16_t sequence=verify.sample.sequence;
  mc_poll();mc_poll();
  assert(verify.pending && verify.sample.sequence==sequence && !samples_delivered);
  stop();assert(!armed);accept_event=true;
  mc_poll();
  assert(samples_delivered==1 && !completions && !verify.pending);
  mc_poll();
  assert(completions==1 && last_event.data.verification.error==ERR_CANCELLED);
  puts("PASS MC/FSM notification: real rotor result after hardware-off, no ISR callback, retry ownership, direct API exclusion, reentrant start rejection, wake cancellation, frozen fault, verify peek/accept and sample-before-terminal");
}

int main(void) {
  current_diagnostic();
  foreground_overcurrent();
  for(int s=-1;s<=1;s+=2)for(int initial=-1;initial<=1;initial+=2)for(int pp=1;pp<=7;pp+=2) {
    reset();sign=s;motor.config.param.direction=initial;poles=pp;motor.config.param.pole_pairs=pp;
    during_arm=waking;assert(mc_start_electrical_alignment(CAL_ELEC_ALIGN_UD)==ERR_NONE);run();
    assert(result().error==ERR_NONE && motor.config.param.direction==s && motor.config.param.electrical_align_valid);
    assert(fabsf(wrapped(motor.config.param.theta_elec_offset_rad-s*zero*pp))<.002f);
    assert(motor.fsm==STATE_IDLE);
  }
  for(int method=1;method<=4;method++) {
    reset();assert(mc_start_electrical_alignment((cal_elec_align_method_t)method)==ERR_NONE);run();
    assert(result().error==ERR_NONE && result().method==method);
  }
  assert(hpeak>1.9f); /* Carrier must actually oscillate, unlike the old 5ms cadence. */
  for(int direction=-1;direction<=1;direction+=2) {
    reset();sign=direction;physical=.63f/poles;field=.63f;
    assert(mc_start_electrical_alignment(CAL_ELEC_ALIGN_HFI)==ERR_NONE);tick();
    while(job.phase==P_HFI)tick();
    assert(fabsf(wrapped(2*(job.best_angle-.63f)))*.5f<_PI/36);
    run();assert(result().error==ERR_NONE && motor.config.param.direction==direction);
  }
  reset();assert(mc_start_electrical_alignment(CAL_ELEC_ALIGN_HFI)==ERR_NONE);tick();now+=500;tick();
  assert(result().error==ERR_TIMEOUT && !armed);
  reset();flat_hfi=true;assert(mc_start_electrical_alignment(CAL_ELEC_ALIGN_HFI)==ERR_NONE);run();
  assert(result().error==ERR_ALIGIN_FAILED && motor.config.param.theta_elec_offset_rad==1.23f);
  reset();assert(mc_start_electrical_alignment(CAL_ELEC_ALIGN_HFI)==ERR_NONE);
  for(unsigned i=0;i<700;i++) {tick();}
  stop();assert(result().error==ERR_CANCELLED);
  reset();stuck=true;assert(mc_start_electrical_alignment(0)==ERR_NONE);run();
  assert(result().error==ERR_ALIGIN_FAILED && motor.config.param.theta_elec_offset_rad==1.23f && motor.fsm==STATE_FAULT);
  reset();poles=7;assert(mc_start_electrical_alignment(0)==ERR_NONE);run();assert(result().error==ERR_ALIGIN_FAILED);
  reset();jitter=true;zero=0;assert(mc_start_electrical_alignment(0)==ERR_NONE);run();assert(result().error==ERR_NONE);
  /* Every reachable UD stage can be stopped without fault or further PWM. */
  for(unsigned phase=P_FIRST;phase<=P_FINAL;phase++) {
    reset();motor.config.param.electrical_align_valid=true;assert(mc_start_electrical_alignment(0)==ERR_NONE);
    for(unsigned i=0;i<500000 && job.phase!=phase;i++) tick();
    assert(job.phase==phase);stop();unsigned before=writes;for(unsigned i=0;i<3;i++) tick();
    assert(writes==before && !armed && !motor.fault.latched && result().error==ERR_CANCELLED);
    assert(motor.config.param.theta_elec_offset_rad==1.23f && motor.config.param.direction==1 && motor.config.param.electrical_align_valid);
  }
  reset();during_arm=cancel_waking;assert(mc_start_electrical_alignment(0)==ERR_STATE);assert(!armed && result().error==ERR_CANCELLED);
  reset();during_arm=fault_waking;assert(mc_start_electrical_alignment(0)==ERR_FAULT_LATCHED);assert(!armed && result().error==ERR_FAULT_LATCHED);
  reset();after_arm=cancel_waking;assert(mc_start_electrical_alignment(0)==ERR_STATE);assert(!armed && !writes);
  reset();arm_fail=true;assert(mc_start_electrical_alignment(0)==ERR_STATE);assert(!armed);
  reset();assert(mc_start_electrical_alignment(0)==ERR_NONE);tick();fail_voltage=true;tick();
  assert(!armed && result().error==ERR_FAULT_LATCHED && motor.fsm==STATE_FAULT);
  reset();assert(mc_start_electrical_alignment(0)==ERR_NONE);tick();motor_disarm(&motor);tick();
  assert(!armed && motor.fsm==STATE_IDLE && result().error==ERR_CANCELLED);
  reset();assert(mc_start_electrical_alignment(0)==ERR_NONE);tick();stop();
  assert(foc_fsm_request_running(&motor)==ERR_NONE);tick();assert(armed && normal_calls==1);stop();
  assert(mc_start_electrical_alignment(0)==ERR_NONE);tick();assert(armed && cal_alignment_active(&motor));stop();
  reset();foc_fsm_next_state(&motor,STATE_ELECTRICAL_ALIGNMENT);tick();assert(motor.fsm==STATE_IDLE && !armed);
  reset();motor.current_offset_cal_done=false;assert(mc_start_electrical_alignment(0)==ERR_OFFSET_CAL);
  reset();assert(mc_start_electrical_alignment((cal_elec_align_method_t)255)==ERR_PARAM);
  reset();assert(mc_start_electrical_alignment(0)==ERR_NONE);tick();job.elapsed_us=30000000u;tick();
  assert(result().error==ERR_TIMEOUT && motor.fsm==STATE_FAULT && !armed);
  verification();
  notifications();
  puts("PASS real alignment + FSM: 16 UD direction/pole combinations, all methods, wrap, stall/pole faults, every UD stage stop, wake cancellation/fault, modulation failure, external disarm, cross-job handoff and raw state admission");
  return 0;
}
