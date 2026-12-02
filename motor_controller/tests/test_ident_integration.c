#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "motor.h"
#include "mc_interface.h"
#include "foc_fault.h"
#include "foc_fsm.h"
#include "identification/foc_identification.h"
#include "identification/ident_protocol.h"
#include "foc_modulation.h"
#include "at32_foc_timing.h"

bool cal_alignment_active(const motor_handle_t *m) { (void)m;return false; }
bool cal_alignment_step(motor_handle_t *m) { (void)m;return false; }
error_t cal_alignment_prepare(motor_handle_t *m,cal_elec_align_method_t method) { (void)m;(void)method;return ERR_NOT_IMPL; }
error_t cal_verification_prepare(motor_handle_t *m) { (void)m;return ERR_NOT_IMPL; }
bool cal_alignment_begin(motor_handle_t *m) { (void)m;return false; }

static motor_handle_t motor;
static bool s_auto_align_pending;
static motor_runtime_t runtime;
static unsigned mask, armed, writes;
static uint32_t now;
static uint8_t response[32];
static unsigned replies, terminals;
static bool encoder_cal;
static void (*during_arm)(void);
static unsigned disarm_calls, shutdown_calls, releases;
static bool arm_fails, voltage_fault;
static unsigned running_calls;
motor_handle_t *motor_get_handler(void) { return &motor; }
motor_runtime_t *motor_runtime(motor_handle_t *m) { return m==&motor?&runtime:NULL; }
uint32_t __get_PRIMASK(void) { return mask; }
void __disable_irq(void) { mask=1; }
void __set_PRIMASK(uint32_t x) { mask=x; }
void __DMB(void) { }
uint32_t dwt_get_ticks_us(void) { return now; }
uint32_t dwt_get_ticks(void) { return now*180u; }
uint32_t dwt_ticks_to_us(uint32_t t) { return t/180u; }
void motor_arm(motor_handle_t *m) {
  assert(!mask);
  if (during_arm) during_arm();
  /* Even if an in-flight wake-up completes after cancellation, the request
   * must reject commit and switch the power stage back off. */
  armed=!arm_fails; m->out.pwm_enable=armed;
}
static int s_motor_driver;
static void hardware_off(void) {
  /* Real motor.c must revoke output first, then notify jobs AFTER hardware off. */
  assert(runtime.run_enable==MOTOR_RUN_OFF && !motor.out.pwm_enable);
  if(foc_ident_active(&motor)) ++releases;
  armed=0;
}
void motor_driver_disarm(int *driver) { (void)driver;++disarm_calls;hardware_off(); }
void motor_driver_shutdown(int *driver) { (void)driver;++shutdown_calls;hardware_off(); }
void foc_sweep_on_disarm(motor_handle_t *m) { (void)m; }
void cal_alignment_on_disarm(motor_handle_t *m) { assert(!armed && !foc_ident_active(m)); }
#include "ident_disarm.inc"
bool motor_is_armed(const motor_handle_t *m) { (void)m; return armed!=0; }
void foc_run_running(motor_handle_t *m,bool outer,uint32_t start) {
  (void)m;(void)outer;(void)start;assert(armed && runtime.run_enable==MOTOR_RUN_READY);++running_calls;
}
void motor_fault_raise(motor_handle_t *m,fault_t f) { m->fault.latched|=f; }
int motor_fault_is_latched(const motor_handle_t *m) { return m->fault.latched!=0; }
error_t foc_pid_clear(pid_state_t *p) { memset(p,0,sizeof(*p));return ERR_NONE; }
bool mc_kth71_cal_active(void) { return encoder_cal; }
error_t mc_start_electrical_alignment(cal_elec_align_method_t method) { (void)method;return ERR_NOT_IMPL; }
error_t mc_disable(void) { motor_disarm(&motor); foc_fsm_next_state(&motor,motor_fault_is_latched(&motor)?STATE_FAULT:STATE_IDLE); return ERR_NONE; }
#include "ident_commands.inc"
void foc_voltage(motor_handle_t *m,float uq,float ud,float angle) {
  foc_modulation_t mod;
  assert(armed && !m->fault.latched);
  if (voltage_fault) { motor_fault_raise(m,FAULT_PARAM);motor_disarm(m);return; }
  assert(foc_modulate_voltage(ud,uq,angle,m->state.vbus_filtered,AT32_FOC_CURRENT_MAX_DUTY,&mod));
  m->out.duty_a=mod.duty_a; m->out.duty_b=mod.duty_b; m->out.duty_c=mod.duty_c; writes++;
}
static void reply(uint8_t cmd,const uint8_t *p,uint8_t n) {
  assert(cmd>=IDENT_CMD_CONTROL && cmd<=IDENT_CMD_APPLY && n==28);
  ++replies; if(cmd==IDENT_CMD_CONTROL) ++terminals;
  memcpy(response,p,n);
}
static foc_ident_status_t status(void) { foc_ident_status_t s;foc_ident_status(&s);assert(mask==0);return s; }
static void reset(void) {
  foc_fsm_stop_identification(&motor); memset(&motor,0,sizeof(motor));memset(&runtime,0,sizeof(runtime));
  ident_protocol_reset();replies=terminals=0;memset(response,0xff,sizeof(response));
  armed=mask=writes=0; during_arm=NULL; now=0xffffff00u;encoder_cal=false;
  disarm_calls=shutdown_calls=releases=0;arm_fails=voltage_fault=false;
  motor.config.limits.id_limit=motor.config.limits.iq_limit=2;
  motor.config.limits.sw_ocp=2;
  motor.config.limits.vd_limit=motor.config.limits.vq_limit=5;
  motor.config.param.pole_pairs=5;motor.config.param.direction=DIR_CW;
  motor.config.param.phase_resistance=9;motor.config.param.inductance_d=0.01f;
  motor.config.param.inductance_q=0.02f;motor.config.param.flux_linkage=0.04f;
  motor.state.vbus_filtered=24;motor.state.theta_elec_rad=0.4f;
  motor.current_offset_cal_done=true;runtime.electrical_align_done=true;
}
static void tick(void) { now+=50;foc_fsm_loop(&motor,true,dwt_get_ticks()); }
static void lifecycle(void) {
  reset();
  runtime.electrical_align_done=false;
  assert(foc_fsm_start_identification(&motor,IDENT_ALL,NULL)==ERR_ALIGIN_FAILED && !armed);
  runtime.electrical_align_done=true; motor.current_offset_cal_done=false;
  assert(foc_fsm_start_identification(&motor,IDENT_ALL,NULL)==ERR_OFFSET_CAL);
  motor.current_offset_cal_done=true;
  assert(foc_fsm_start_identification(&motor,IDENT_ALL,NULL)==ERR_NONE && armed);
  tick(); assert(writes && motor.fsm==STATE_RSLS_CALIBRATION);
  assert(foc_fsm_start_identification(&motor,IDENT_RSLS,NULL)==ERR_STATE);
  assert(foc_ident_apply(&motor)==ERR_STATE);
  foc_fsm_stop_identification(&motor);assert(!armed && motor.fsm==STATE_IDLE && status().stage==IDENT_CANCELLED);
  assert(motor.config.param.phase_resistance==9);
  assert(foc_fsm_start_identification(&motor,IDENT_ALL,NULL)==ERR_NONE);
  motor_shutdown(&motor); assert(!foc_ident_active(&motor) && status().stage==IDENT_CANCELLED);
  assert(motor.fsm==STATE_RSLS_CALIBRATION); /* Hardware callback does not set the FSM. */
  tick(); assert(motor.fsm==STATE_IDLE);
  assert(foc_fsm_start_identification(&motor,IDENT_ALL,NULL)==ERR_NONE);
  motor.fault.latched=FAULT_GATE_DRIVER;foc_on_fault_latched(&motor);
  assert(!armed && motor.fsm==STATE_FAULT && status().error==IDENT_EXTERNAL);
  reset();assert(foc_fsm_start_identification(&motor,IDENT_ALL,NULL)==ERR_NONE);
  tick();now+=500;tick();assert(!armed && status().error==IDENT_TIMING);
  reset();assert(foc_fsm_start_identification(&motor,IDENT_RSLS,NULL)==ERR_NONE);
  motor.state.phase_current.ampere[1]=NAN;tick();assert(!armed && status().error==IDENT_NONFINITE);
  reset();assert(foc_fsm_start_identification(&motor,IDENT_RSLS,NULL)==ERR_NONE);
  motor.state.vbus_filtered=4;tick();assert(!armed && status().error==IDENT_VOLTAGE);
}
static void identification_and_wire(void) {
  /* v1, RSLS, 300 mA, 3 V, 0.2 V, 200 Hz, 20 rad/s, 1 A, 30 rad/s */
  const uint8_t start[16]={1,1,1,44,11,184,0,200,0,200,7,208,3,232,11,184};
  const uint8_t version=1;
  float id=0,iq=0;
  reset();
  assert(!ident_protocol_handle(&motor,0x90,start,16,reply));
  ident_protocol_handle(&motor,IDENT_CMD_CONTROL,start,1,reply);assert(response[1]==ERR_PARAM&&!armed);
  encoder_cal=true;ident_protocol_handle(&motor,IDENT_CMD_CONTROL,start,16,reply);
  assert(response[1]==ERR_CALIBRATING&&!armed);encoder_cal=false;
  unsigned before=replies;
  ident_protocol_handle(&motor,IDENT_CMD_CONTROL,start,16,reply);assert(replies==before && armed);
  ident_protocol_poll(&motor,reply);assert(replies==before);
  for(unsigned k=0;k<100000 && foc_ident_active(&motor);k++) {
    float alpha=(2*motor.out.duty_a-motor.out.duty_b-motor.out.duty_c)*8;
    float beta=(motor.out.duty_b-motor.out.duty_c)*24*ONE_DIV_SQRT_3;
    float sn=sinf(0.4f), cs=cosf(0.4f);
    float vd=alpha*cs+beta*sn, vq=-alpha*sn+beta*cs;
    id=vd/1.5f+(id-vd/1.5f)*expf(-1.5f*0.00005f/0.0012f);
    iq=vq/1.5f+(iq-vq/1.5f)*expf(-1.5f*0.00005f/0.0018f);
    motor.state.i_d=id;motor.state.i_q=iq;
    motor.state.phase_current.ampere[0]=sqrtf(id*id+iq*iq);
    tick();
  }
  ident_protocol_poll(&motor,reply);assert(response[1]==ERR_NONE && response[2]==IDENT_DONE && !armed);
  unsigned count=terminals;ident_protocol_poll(&motor,reply);assert(terminals==count);
  foc_ident_status_t s=status();
  printf("adapter stage=%d error=%d Rs=%g Ld=%g Lq=%g\n",s.stage,s.error,s.result.rs,s.result.ld,s.result.lq);
  assert(s.stage==IDENT_DONE && !armed && motor.fsm==STATE_IDLE);
  assert(disarm_calls==1 && releases==1 && shutdown_calls==0);
  assert(fabsf(s.result.rs-1.5f)<0.02f && fabsf(s.result.ld-0.0012f)<0.00005f);
  assert(motor.config.param.phase_resistance==9);
  ident_config_t invalid;
  foc_ident_defaults(&motor,&invalid);invalid.injection_hz=NAN;
  assert(foc_fsm_start_identification(&motor,IDENT_ALL,&invalid)==ERR_PARAM);
  foc_ident_status_t unchanged=status();
  assert(unchanged.stage==IDENT_DONE && unchanged.result.valid==s.result.valid);
  assert(unchanged.result.rs==s.result.rs && unchanged.result.ld==s.result.ld && !armed);
  motor.config.param.pole_pairs=6;assert(foc_ident_apply(&motor)==ERR_STATE);
  motor.config.param.pole_pairs=5;
  ident_protocol_handle(&motor,IDENT_CMD_APPLY,&version,1,reply);
  assert(response[1]==0 && response[2]==IDENT_DONE && response[4]==1);
  assert(motor.config.param.phase_resistance==s.result.rs && motor.config.param.flux_linkage==0.04f);
  ident_protocol_handle(&motor,IDENT_CMD_STATUS,&version,1,reply);
  uint32_t bits=(uint32_t)response[12]<<24|(uint32_t)response[13]<<16|(uint32_t)response[14]<<8|response[15];
  float rs;memcpy(&rs,&bits,4);assert(rs==s.result.rs);
}
static void manual_restart(void) {
  const uint8_t start[2]={1,3},stop[2]={1,0};
  reset();
  /* First commissioning, cancellation and retry use the same normal image. */
  ident_protocol_handle(&motor,IDENT_CMD_CONTROL,start,2,reply);
  assert(armed);
  ident_protocol_handle(&motor,IDENT_CMD_CONTROL,stop,2,reply);
  assert(!armed);ident_protocol_poll(&motor,reply);
  assert(response[1]==ERR_CANCELLED && response[2]==IDENT_CANCELLED);
  ident_protocol_handle(&motor,IDENT_CMD_CONTROL,start,2,reply);
  assert(armed);
  motor.fault.latched=FAULT_GATE_DRIVER;foc_on_fault_latched(&motor);
  ident_protocol_poll(&motor,reply);assert(response[1]==ERR_FAULT_LATCHED && response[2]==IDENT_FAILED);
  ident_protocol_handle(&motor,IDENT_CMD_CONTROL,start,2,reply);
  assert(response[1]==ERR_FAULT_LATCHED && !armed);
  /* Clearing the fault must not start a new identification automatically. */
  motor.fault.latched=motor.fault.status=0;foc_fsm_next_state(&motor,STATE_IDLE);
  foc_fsm_loop(&motor,true,dwt_get_ticks());assert(!armed && !foc_ident_active(&motor));
  ident_protocol_handle(&motor,IDENT_CMD_CONTROL,start,2,reply);
  assert(armed);
  foc_fsm_stop_identification(&motor);
  ident_protocol_poll(&motor,reply);
  for(unsigned len=3;len<16;len++) {
    uint8_t truncated[16]={1,3};
    ident_protocol_handle(&motor,IDENT_CMD_CONTROL,truncated,(uint8_t)len,reply);
    assert(response[1]==ERR_PARAM && !armed);
  }
}
static void deferred_replies(void) {
  const uint8_t start[]={1,3}, version=1;
  reset();
  ident_protocol_handle(&motor,IDENT_CMD_CONTROL,start,2,reply);
  assert(!replies && armed);tick();
  ident_protocol_handle(&motor,IDENT_CMD_STATUS,&version,1,reply);
  assert(replies==1 && !terminals && response[2]==IDENT_RS_LOW);
  ident_protocol_poll(&motor,reply);assert(replies==1);
  motor.state.phase_current.ampere[0]=1.6f;tick();
  assert(!armed && status().stage==IDENT_FAILED && status().error==IDENT_CURRENT);
  /* Full TX queue delays polling. A new request must not overwrite the result. */
  ident_protocol_handle(&motor,IDENT_CMD_CONTROL,start,2,reply);
  assert(response[1]==ERR_CALIBRATING && !armed);
  ident_protocol_poll(&motor,reply);
  assert(response[1]==ERR_FAIL && response[2]==IDENT_FAILED && response[3]==IDENT_CURRENT);
  unsigned count=terminals;
  for(unsigned i=0;i<5;i++)ident_protocol_poll(&motor,reply);
  assert(terminals==count);
  ident_protocol_handle(&motor,IDENT_CMD_CONTROL,start,2,reply);assert(armed);
  mc_disable();ident_protocol_poll(&motor,reply);
  assert(response[1]==ERR_CANCELLED && response[2]==IDENT_CANCELLED && !armed);
  ident_protocol_handle(&motor,IDENT_CMD_CONTROL,start,2,reply);assert(armed);
  motor.fault.latched=FAULT_SW_OVERCURRENT;foc_on_fault_latched(&motor);
  motor.fault.latched=0; /* Clearing a later fault must not rewrite the terminal snapshot. */
  ident_protocol_poll(&motor,reply);
  assert(response[1]==ERR_FAULT_LATCHED && response[3]==IDENT_EXTERNAL);
}
static void fsm_requests_and_exit(void) {
  reset();runtime.electrical_align_done=false;
  foc_fsm_request_calibration(&motor,STATE_RSLS_CALIBRATION);
  assert(motor.fsm==STATE_IDLE && !armed && !foc_ident_active(&motor));
  runtime.electrical_align_done=true;
  foc_fsm_request_calibration(&motor,STATE_RSLS_CALIBRATION);
  assert(motor.fsm==STATE_RSLS_CALIBRATION && armed && foc_ident_active(&motor));
  tick();assert(writes==1); /* FSM alone advances exactly one output per tick. */
  motor.ctrl_mode=CTRL_MODE_CST;
  foc_fsm_request_running(&motor); /* Public enable admission rejects calibration. */
  assert(motor.fsm==STATE_RSLS_CALIBRATION);
  foc_fsm_next_state(&motor,STATE_RUNNING);
  assert(motor.fsm==STATE_RUNNING && armed && foc_ident_active(&motor));
  assert(status().stage==IDENT_RS_LOW && writes==1); /* Pure setter. */
  tick(); /* Exit releases calibration; unprepared RUNNING cannot enable output. */
  assert(motor.fsm==STATE_IDLE && !armed && !foc_ident_active(&motor));
  assert(status().stage==IDENT_CANCELLED && writes==1);
  foc_fsm_next_state(&motor,STATE_IDLE);tick();assert(!armed);
  foc_fsm_request_calibration(&motor,STATE_FLUX_CALIBRATION);
  assert(motor.fsm==STATE_FLUX_CALIBRATION && armed);
  tick();assert(writes==2);
  foc_fsm_next_state(&motor,STATE_IDLE);
  assert(armed && foc_ident_active(&motor));
  tick();assert(!armed && status().stage==IDENT_CANCELLED);
  /* A raw calibration state assignment cannot create/arm a measurement. */
  foc_fsm_next_state(&motor,STATE_RSLS_CALIBRATION);tick();
  assert(motor.fsm==STATE_IDLE && !armed && writes==2);
  /* Invalid requests and same-state requests also have no lifecycle effects. */
  foc_fsm_next_state(&motor,(fsm_state_t)-1);
  foc_fsm_next_state(&motor,STATE_MAX);
  assert(motor.fsm==STATE_IDLE);

}
static void fsm_rsls_to_flux(void) {
  float id=0,iq=0;
  reset();assert(foc_fsm_start_identification(&motor,IDENT_ALL,NULL)==ERR_NONE);
  for(unsigned k=0;k<100000 && motor.fsm==STATE_RSLS_CALIBRATION;k++) {
    float alpha=(2*motor.out.duty_a-motor.out.duty_b-motor.out.duty_c)*8;
    float beta=(motor.out.duty_b-motor.out.duty_c)*24*ONE_DIV_SQRT_3;
    float sn=sinf(.4f),cs=cosf(.4f),vd=alpha*cs+beta*sn,vq=-alpha*sn+beta*cs;
    id=vd/1.5f+(id-vd/1.5f)*expf(-1.5f*.00005f/.0012f);
    iq=vq/1.5f+(iq-vq/1.5f)*expf(-1.5f*.00005f/.0018f);
    motor.state.i_d=id;motor.state.i_q=iq;
    motor.state.phase_current.ampere[0]=sqrtf(id*id+iq*iq);
    tick();
  }
  assert(motor.fsm==STATE_FLUX_CALIBRATION && foc_ident_active(&motor) && armed);
  assert(status().stage==IDENT_SPIN);
  unsigned before=writes;tick();assert(writes==before+1);
  foc_fsm_stop_identification(&motor);assert(motor.fsm==STATE_IDLE && !armed);
}
static void waking_ticks(void) {
  for (unsigned i=0;i<100;i++) tick();
  assert(writes==0 && foc_ident_active(&motor) && status().elapsed_ms==0);
}
static void waking_stop(void) { waking_ticks();foc_fsm_stop_identification(&motor); }
static void waking_fault(void) {
  waking_ticks();motor.fault.latched=FAULT_GATE_DRIVER;foc_on_fault_latched(&motor);
}
static void waking_other_request(void) {
  waking_ticks();foc_fsm_next_state(&motor,STATE_ELECTRICAL_ALIGNMENT);
}
static void startup_interleavings(void) {
  reset();during_arm=waking_ticks;
  assert(foc_fsm_start_identification(&motor,IDENT_ALL,NULL)==ERR_NONE);
  tick();assert(writes==1 && status().stage==IDENT_RS_LOW);
  reset();during_arm=waking_ticks;
  assert(foc_fsm_start_identification(&motor,IDENT_FLUX,NULL)==ERR_NONE);
  tick();assert(writes==1 && motor.fsm==STATE_FLUX_CALIBRATION);
  reset();during_arm=waking_stop;
  assert(foc_fsm_start_identification(&motor,IDENT_ALL,NULL)==ERR_STATE);
  assert(!armed && !writes && !foc_ident_active(&motor) && motor.fsm==STATE_IDLE);
  assert(status().stage==IDENT_CANCELLED);
  reset();during_arm=waking_fault;
  assert(foc_fsm_start_identification(&motor,IDENT_ALL,NULL)==ERR_STATE);
  assert(!armed && !writes && motor.fsm==STATE_FAULT && status().error==IDENT_EXTERNAL);
  reset();during_arm=waking_other_request;
  assert(foc_fsm_start_identification(&motor,IDENT_ALL,NULL)==ERR_STATE);
  assert(!armed && !writes && motor.fsm==STATE_ELECTRICAL_ALIGNMENT);
  /* Abort notifications cannot rewrite an independently requested target. */
  reset();assert(foc_fsm_start_identification(&motor,IDENT_ALL,NULL)==ERR_NONE);
  tick();foc_fsm_next_state(&motor,STATE_FAULT);motor_shutdown(&motor);
  assert(motor.fsm==STATE_FAULT && !armed);tick();assert(motor.fsm==STATE_FAULT);
  /* Several requests before a tick: only the last state is entered. */
  reset();assert(foc_fsm_start_identification(&motor,IDENT_ALL,NULL)==ERR_NONE);
  foc_fsm_stop_identification(&motor);
  assert(foc_fsm_start_identification(&motor,IDENT_FLUX,NULL)==ERR_NONE);
  tick();assert(writes==1 && motor.fsm==STATE_FLUX_CALIBRATION);
  foc_fsm_stop_identification(&motor);
}
static void single_cleanup(void) {
  reset();assert(mc_start_calibration(MC_CAL_SEQUENCE)==ERR_NONE);tick();
  mc_stop_calibration();assert(disarm_calls==1 && releases==1 && motor.fsm==STATE_IDLE);
  mc_stop_calibration();foc_fsm_stop_identification(&motor);
  assert(disarm_calls==1 && releases==1); /* Repeated commands do no extra work. */
  tick();assert(disarm_calls==2 && releases==1); /* Generic IDLE safety entry only. */
  assert(status().stage==IDENT_CANCELLED);
  /* Inactive identification stop cannot touch RUNNING, including sweep. */
  motor.fsm=STATE_RUNNING;armed=1;foc_fsm_stop_identification(&motor);mc_stop_calibration();
  assert(motor.fsm==STATE_RUNNING && armed && disarm_calls==2);
  reset();assert(mc_start_calibration(MC_CAL_RSLS)==ERR_NONE);tick();
  foc_fsm_next_state(&motor,STATE_IDLE);tick();
  assert(disarm_calls==1 && releases==1 && !armed);
  reset();assert(mc_start_calibration(MC_CAL_RSLS)==ERR_NONE);
  motor.state.vbus_filtered=4;tick();
  assert(disarm_calls==1 && releases==1 && status().error==IDENT_VOLTAGE);
  reset();assert(mc_start_calibration(MC_CAL_RSLS)==ERR_NONE);
  motor.fault.latched=FAULT_GATE_DRIVER;tick();
  assert(shutdown_calls==1 && disarm_calls==0 && releases==1 && motor.fsm==STATE_FAULT);
  foc_on_fault_latched(&motor);foc_fsm_stop_identification(&motor);tick();
  assert(shutdown_calls==1 && disarm_calls==0 && status().error==IDENT_EXTERNAL);
  reset();assert(mc_start_calibration(MC_CAL_RSLS)==ERR_NONE);voltage_fault=true;tick();
  assert(disarm_calls==1 && shutdown_calls==1 && releases==1 && motor.fsm==STATE_FAULT);
  /* Driver wake failure is a failed start, not a user cancellation. */
  reset();arm_fails=true;
  assert(mc_start_calibration(MC_CAL_FLUX)==ERR_STATE);
  assert(disarm_calls==1 && releases==1 && !armed && status().stage==IDENT_FAILED);
  assert(status().error==IDENT_EXTERNAL && motor.fsm==STATE_IDLE);
  reset();encoder_cal=true;
  assert(mc_start_calibration(MC_CAL_RSLS)==ERR_CALIBRATING && !armed && releases==0);
  /* Legacy non-identification calibration stop keeps fault priority. */
  reset();motor.fsm=STATE_ELECTRICAL_ALIGNMENT;armed=1;motor.fault.latched=FAULT_PARAM;
  mc_stop_calibration();assert(!armed && disarm_calls==1 && motor.fsm==STATE_FAULT);
}
static void restart_between_states(void) {
  reset();motor.ctrl_mode=CTRL_MODE_CST;
  assert(foc_fsm_request_running(&motor)==ERR_NONE);tick();
  assert(runtime.fsm_active_state==STATE_RUNNING);
  /* Stop then identify before the next ISR: stale entered state must not
   * disarm the new identification context. */
  motor_disarm(&motor);foc_fsm_next_state(&motor,STATE_IDLE);
  assert(mc_start_calibration(MC_CAL_RSLS)==ERR_NONE);tick();
  assert(armed && foc_ident_active(&motor) && writes==1);
  mc_stop_calibration();
  unsigned before=running_calls;
  assert(foc_fsm_request_running(&motor)==ERR_NONE);tick();
  assert(armed && running_calls==before+1 && !foc_ident_active(&motor));
  /* Leaving an active RUNNING operation revokes its output permission. */
  foc_fsm_next_state(&motor,STATE_FLUX_CALIBRATION);tick();
  assert(!armed && runtime.run_enable==MOTOR_RUN_OFF && motor.fsm==STATE_IDLE);
}
int main(void) { lifecycle();identification_and_wire();manual_restart();deferred_replies();fsm_requests_and_exit();fsm_rsls_to_flux();startup_interleavings();single_cleanup();restart_between_states();
  puts("PASS identification lifecycle, PWM reconstruction, wire, apply, manual restart and FSM-owned dispatch/exit");return 0; }
