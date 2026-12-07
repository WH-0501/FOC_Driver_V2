#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "motor.h"
#include "mc_interface.h"
#include "foc_fault.h"
#include "foc_fsm.h"
#include "identification/foc_identification.h"
#include "comm/protocol/custom/can_fd_custom.h"
#include "comm/protocol/custom/can_fd_custom_codec.h"
#include "foc_modulation.h"
#include "at32_foc_timing.h"

bool cal_alignment_active(const motor_handle_t *m) { (void)m;return false; }
bool cal_alignment_step(motor_handle_t *m) { (void)m;return false; }
error_t cal_alignment_prepare(motor_handle_t *m,cal_elec_align_method_t method) { (void)m;(void)method;return ERR_NOT_IMPL; }
error_t cal_verification_prepare(motor_handle_t *m) { (void)m;return ERR_NOT_IMPL; }
bool cal_alignment_begin(motor_handle_t *m) { (void)m;return false; }

bool cal_alignment_result(cal_alignment_result_t *r) { (void)r;return false; }
bool cal_verification_sample(cal_verify_sample_t *s,bool consume) { (void)s;(void)consume;return false; }
bool cal_verification_result(cal_verify_result_t *r) { (void)r;return false; }
static motor_handle_t motor;
void foc_sense_poll_vbus(motor_handle_t *m) { (void)m; }
void mc_kth71_cal_service(void) {}
void motor_fault_protect(motor_handle_t *m) { (void)m; }
static motor_runtime_t runtime;
static unsigned mask, armed, writes;
static uint32_t now;
static uint8_t response[48];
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
error_t mc_disable(void) { motor_disarm(&motor); foc_fsm_next_state(&motor,motor_fault_is_latched(&motor)?STATE_FAULT:STATE_IDLE); return ERR_NONE; }
#include "ident_commands.inc"
void foc_voltage(motor_handle_t *m,float uq,float ud,float angle) {
  foc_modulation_t mod;
  assert(armed && !m->fault.latched);
  if (voltage_fault) { motor_fault_raise(m,FAULT_PARAM);motor_disarm(m);return; }
  assert(foc_modulate_voltage(ud,uq,angle,m->state.vbus_filtered,AT32_FOC_CURRENT_MAX_DUTY,&mod));
  m->out.duty_a=mod.duty_a; m->out.duty_b=mod.duty_b; m->out.duty_c=mod.duty_c; writes++;
}
static bool reply(uint8_t cmd,const uint8_t *p,uint8_t n) {
  assert(cmd>=IDENT_CMD_CONTROL && cmd<=IDENT_CMD_APPLY && (n==40 || n==46));
  ++replies; if(cmd==IDENT_CMD_CONTROL) ++terminals;
  memcpy(response,p,n);
  return true;
}
static unsigned s_reply_drops;
#define can_fd_custom_queue_reply reply
#include "ident_wire.inc"
static bool wire_command(uint8_t cmd,const uint8_t *p,uint8_t len) {
  if(cmd<IDENT_CMD_CONTROL||cmd>IDENT_CMD_APPLY)return false;
  handle_identification(&motor,cmd,p,len);return true;
}
static foc_ident_status_t status(void) { foc_ident_status_t s;foc_ident_status(&s);assert(mask==0);return s; }
static void reset(void) {
  mc_stop_identification(); memset(&motor,0,sizeof(motor));memset(&runtime,0,sizeof(runtime));
  s_calibration_reply.notify=NULL;
  foc_fsm_init(&motor);replies=terminals=0;memset(response,0xff,sizeof(response));
  armed=mask=writes=0; during_arm=NULL; now=0xffffff00u;encoder_cal=false;
  disarm_calls=shutdown_calls=releases=0;arm_fails=voltage_fault=false;
  motor.config.limits.id_limit=motor.config.limits.iq_limit=2;
  motor.config.limits.sw_ocp=2;
  motor.config.limits.vd_limit=motor.config.limits.vq_limit=5;
  motor.config.param.pole_pairs=5;motor.config.param.direction=DIR_CW;
  motor.config.param.phase_resistance=9;motor.config.param.inductance_d=0.01f;
  motor.config.param.inductance_q=0.02f;motor.config.param.flux_linkage=0.04f;
  motor.state.vbus_filtered=24;motor.state.theta_elec_rad=0.4f;
  motor.current_offset_cal_done=true;motor.config.param.electrical_align_valid=true;
}
static void tick(void) { now+=50;foc_fsm_loop(&motor,true,dwt_get_ticks()); }
static void lifecycle(void) {
  reset();
  motor.config.param.electrical_align_valid=false;
  assert(mc_start_calibration(MC_CAL_SEQUENCE)==ERR_ALIGIN_FAILED && !armed);
  motor.config.param.electrical_align_valid=true; motor.current_offset_cal_done=false;
  assert(mc_start_calibration(MC_CAL_SEQUENCE)==ERR_OFFSET_CAL);
  motor.current_offset_cal_done=true;
  assert(mc_start_calibration(MC_CAL_SEQUENCE)==ERR_NONE && armed);
  tick(); assert(writes && motor.fsm==STATE_IDENTIFICATION);
  assert(mc_start_calibration(MC_CAL_RSLS)==ERR_CALIBRATING);
  assert(foc_ident_apply(&motor)==ERR_STATE);
  mc_stop_identification();assert(!armed && motor.fsm==STATE_IDLE && status().stage==IDENT_CANCELLED);
  assert(motor.config.param.phase_resistance==9);
  assert(mc_start_calibration(MC_CAL_SEQUENCE)==ERR_NONE);
  motor_shutdown(&motor); assert(!foc_ident_active(&motor) && status().stage==IDENT_CANCELLED);
  assert(motor.fsm==STATE_IDENTIFICATION); /* Hardware callback does not set the FSM. */
  tick(); assert(motor.fsm==STATE_IDLE);
  assert(mc_start_calibration(MC_CAL_SEQUENCE)==ERR_NONE);
  motor.fault.latched=FAULT_GATE_DRIVER;foc_on_fault_latched(&motor);
  assert(!armed && motor.fsm==STATE_FAULT && status().error==IDENT_EXTERNAL);
  reset();assert(mc_start_calibration(MC_CAL_SEQUENCE)==ERR_NONE);
  tick();now+=500;tick();assert(!armed && status().error==IDENT_TIMING);
  reset();assert(mc_start_calibration(MC_CAL_RSLS)==ERR_NONE);
  motor.state.phase_current.ampere[1]=NAN;tick();assert(!armed && status().error==IDENT_NONFINITE);
  reset();assert(mc_start_calibration(MC_CAL_RSLS)==ERR_NONE);
  motor.state.vbus_filtered=4;tick();assert(!armed && status().error==IDENT_VOLTAGE);
}
static void applied_voltage(float *alpha,float *beta) {
  /* Independent board model: integer timer compares, then line voltage. */
  int a=(int)(motor.out.duty_a*AT32_FOC_TIMER_ARR);
  int b=(int)(motor.out.duty_b*AT32_FOC_TIMER_ARR);
  int c=(int)(motor.out.duty_c*AT32_FOC_TIMER_ARR);
  *alpha=(2*a-b-c)*(24.f/(3*AT32_FOC_TIMER_ARR));
  *beta=(b-c)*(24.f/(sqrtf(3.f)*AT32_FOC_TIMER_ARR));
}
static void identification_and_wire(bool reuse_alignment) {
  /* v1, RSLS, 300 mA, 3 V, 0.2 V, 200 Hz, 20 rad/s, 1 A, 30 rad/s */
  const uint8_t start[17]={1,IDENT_RSLS,1,44,11,184,0,200,0,200,7,208,3,232,11,184,1};
  const uint8_t len=reuse_alignment?17:16;
  const uint8_t version=1;
  float id=0,iq=0;
  reset();
  if (reuse_alignment) {
    motor.config.param.electrical_align_valid=0u;
    wire_command(IDENT_CMD_CONTROL,start,16);
    assert(response[1]==ERR_ALIGIN_FAILED && !armed);
    motor.config.param.theta_elec_offset_rad=NAN;
    wire_command(IDENT_CMD_CONTROL,start,17);
    assert(response[1]==ERR_ALIGIN_FAILED && !armed);
    motor.config.param.theta_elec_offset_rad=0.f;
  }
  assert(!wire_command(0x90,start,16));
  wire_command(IDENT_CMD_CONTROL,start,1);assert(response[1]==ERR_PARAM&&!armed);
  encoder_cal=true;wire_command(IDENT_CMD_CONTROL,start,16);
  assert(response[1]==ERR_CALIBRATING&&!armed);encoder_cal=false;
  unsigned before=replies;
  wire_command(IDENT_CMD_CONTROL,start,len);assert(replies==before && armed);
  mc_poll();assert(replies==before);
  for(unsigned k=0;k<100000 && foc_ident_active(&motor);k++) {
    float alpha,beta;applied_voltage(&alpha,&beta);
    float sn=sinf(0.4f), cs=cosf(0.4f);
    float vd=alpha*cs+beta*sn, vq=-alpha*sn+beta*cs;
    id=vd/1.5f+(id-vd/1.5f)*expf(-1.5f*0.00005f/0.0012f);
    iq=vq/1.5f+(iq-vq/1.5f)*expf(-1.5f*0.00005f/0.0018f);
    motor.state.i_d=id;motor.state.i_q=iq;
    motor.state.phase_current.ampere[0]=sqrtf(id*id+iq*iq);
    tick();
  }
  mc_poll();assert(response[1]==ERR_NONE && response[2]==IDENT_DONE && !armed);
  unsigned count=terminals;mc_poll();assert(terminals==count);
  foc_ident_status_t s=status();
  printf("adapter stage=%d error=%d Rs=%g Ld=%g Lq=%g\n",s.stage,s.error,s.result.rs,s.result.ld,s.result.lq);
  assert(s.stage==IDENT_DONE && !armed && motor.fsm==STATE_IDLE);
  assert(disarm_calls==1 && releases==1 && shutdown_calls==0);
  assert(fabsf(s.result.rs-1.5f)<0.02f && fabsf(s.result.ld-0.0012f)<0.00005f);
  assert(motor.config.param.phase_resistance==9);
  ident_config_t invalid;
  foc_ident_defaults(&motor,&invalid);invalid.injection_hz=NAN;
  const mc_calibration_request_t request = {MC_CAL_SEQUENCE, CAL_ELEC_ALIGN_UD, &invalid, reuse_alignment};
  assert(mc_request_calibration(&request,NULL,0)==ERR_PARAM);
  foc_ident_status_t unchanged=status();
  assert(unchanged.stage==IDENT_DONE && unchanged.result.valid==s.result.valid);
  assert(unchanged.result.rs==s.result.rs && unchanged.result.ld==s.result.ld && !armed);
  motor.config.param.pole_pairs=6;assert(foc_ident_apply(&motor)==ERR_STATE);
  motor.config.param.pole_pairs=5;
  wire_command(IDENT_CMD_APPLY,&version,1);
  assert(response[1]==0 && response[2]==IDENT_DONE && response[4]==1u);
  assert(motor.config.param.phase_resistance==s.result.rs && motor.config.param.flux_linkage==0.04f);
  assert(motor.config.param.electrical_align_valid==(reuse_alignment?0u:1u));
  wire_command(IDENT_CMD_STATUS,&version,1);
  uint32_t bits=(uint32_t)response[12]<<24|(uint32_t)response[13]<<16|(uint32_t)response[14]<<8|response[15];
  float rs;memcpy(&rs,&bits,4);assert(rs==s.result.rs);
}
static void manual_restart(void) {
  const uint8_t start[2]={1,3},stop[2]={1,0};
  reset();
  /* First commissioning, cancellation and retry use the same normal image. */
  wire_command(IDENT_CMD_CONTROL,start,2);
  assert(armed);
  wire_command(IDENT_CMD_CONTROL,stop,2);
  assert(!armed);mc_poll();
  assert(response[1]==ERR_CANCELLED && response[2]==IDENT_CANCELLED);
  wire_command(IDENT_CMD_CONTROL,start,2);
  assert(armed);
  motor.fault.latched=FAULT_GATE_DRIVER;foc_on_fault_latched(&motor);
  mc_poll();assert(response[1]==ERR_FAULT_LATCHED && response[2]==IDENT_FAILED);
  wire_command(IDENT_CMD_CONTROL,start,2);
  assert(response[1]==ERR_FAULT_LATCHED && !armed);
  /* Clearing the fault must not start a new identification automatically. */
  motor.fault.latched=motor.fault.status=0;foc_fsm_next_state(&motor,STATE_IDLE);
  foc_fsm_loop(&motor,true,dwt_get_ticks());assert(!armed && !foc_ident_active(&motor));
  wire_command(IDENT_CMD_CONTROL,start,2);
  assert(armed);
  mc_stop_identification();
  mc_poll();
  for(unsigned len=3;len<16;len++) {
    uint8_t truncated[16]={1,3};
    wire_command(IDENT_CMD_CONTROL,truncated,(uint8_t)len);
    assert(response[1]==ERR_PARAM && !armed);
  }
}
static void diagnostic_wire(void) {
  const uint8_t start[]={1,1},version=1;
  reset();wire_command(IDENT_CMD_CONTROL,start,2);
  for(unsigned i=0;i<80000 && foc_ident_active(&motor);i++)tick();
  assert(!armed && status().error==IDENT_RS_CURRENT);
  mc_poll();
  assert(response[1]==ERR_FAIL && response[2]==IDENT_FAILED && response[3]==IDENT_RS_CURRENT);
  assert(response[5]==IDENT_RS_LOW && response[6]==IDENT_RS_LOW && response[7]==1);
  assert(response[28]==0 && response[29]==0 && response[30]==0 && response[31]==0);
  uint32_t bits=(uint32_t)response[36]<<24|(uint32_t)response[37]<<16|(uint32_t)response[38]<<8|response[39];
  float voltage,alpha,beta;memcpy(&voltage,&bits,4);applied_voltage(&alpha,&beta);
  assert(fabsf(voltage-(alpha*cosf(.4f)+beta*sinf(.4f)))<.001f);
  uint8_t terminal[40];memcpy(terminal,response,40);
  wire_command(IDENT_CMD_STATUS,&version,1);
  assert(response[1]==ERR_NONE && memcmp(terminal+2,response+2,38)==0);
}
static void full_rotation(unsigned stop_stage, bool fault) {
  reset();assert(mc_start_calibration(MC_CAL_SEQUENCE)==ERR_NONE);
  float id=0,iq=0,speed=0,pos=0;
  unsigned normal_before=running_calls, last_stage=IDENT_RS_LOW, transitions=0, in_stage=0;
  for(unsigned k=0;k<600001 && foc_ident_active(&motor);k++) {
    float alpha,beta;applied_voltage(&alpha,&beta);
    /* Independent plant: quantized, held STATOR voltage; rotor frame changes
     * continuously within the PWM period. No use of the controller's dq request. */
    for(unsigned j=0;j<25;j++) {
      float theta=.4f+5*pos,sn=sinf(theta),cs=cosf(theta),we=5*speed,h=.000002f;
      float vd=alpha*cs+beta*sn,vq=-alpha*sn+beta*cs;
      float did=(vd-1.5f*id+we*.0018f*iq)/.0012f;
      float diq=(vq-1.5f*iq-we*(.015f+.0012f*id))/.0018f;
      float dw=(7.5f*(.015f*iq+(.0012f-.0018f)*id*iq)-.0002f*speed)/.0003f;
      id+=did*h;iq+=diq*h;speed+=dw*h;pos+=speed*h;
    }
    motor.state.i_d=id;motor.state.i_q=iq;motor.state.phase_current.ampere[0]=hypotf(id,iq);
    motor.state.shaft.velocity_rad_s=speed;motor.state.shaft.position_rad=pos;
    motor.state.theta_elec_rad=angle_normalize(.4f+5*pos);
    tick();unsigned next=status().stage;
    if(next!=last_stage){assert(next==last_stage+1);last_stage=next;transitions++;in_stage=0;}
    if(stop_stage && next==stop_stage && ++in_stage==100) {
      if(fault){motor.fault.latched=FAULT_SW_OVERCURRENT;foc_on_fault_latched(&motor);}
      else mc_disable();
      unsigned before=writes;tick();tick();
      foc_ident_status_t ended=status();
      assert(!armed && writes==before && !ended.result.valid && ended.diagnostic.failed_stage==stop_stage);
      assert(ended.stage==(fault?IDENT_FAILED:IDENT_CANCELLED));
      assert(ended.completion_error==(fault?ERR_FAULT_LATCHED:ERR_CANCELLED));
      assert(motor.fsm==(fault?STATE_FAULT:STATE_IDLE) && motor.config.param.phase_resistance==9);
      assert(running_calls==normal_before);return;
    }
  }
  assert(!stop_stage);
  foc_ident_status_t s=status();
  printf("full FSM rotation: stage=%d error=%d R=%g Ld=%g Lq=%g flux=%g\n",s.stage,s.error,s.result.rs,s.result.ld,s.result.lq,s.result.flux);
  assert(s.stage==IDENT_DONE && s.result.valid==3 && !armed && motor.fsm==STATE_IDLE);
  assert(transitions==6 && running_calls==normal_before);
  assert(fabsf(s.result.rs-1.5f)<.03f && fabsf(s.result.ld-.0012f)<.000072f);
  assert(fabsf(s.result.lq-.0018f)<.000108f && fabsf(s.result.flux-.015f)<.00045f);
}
static void invalid_pwm(void) {
  reset();assert(mc_start_calibration(MC_CAL_RSLS)==ERR_NONE);
  motor.out.duty_a=NAN;tick();assert(!armed && status().error==IDENT_VOLTAGE);
}
static void deferred_replies(void) {
  const uint8_t start[]={1,3}, version=1;
  reset();
  wire_command(IDENT_CMD_CONTROL,start,2);
  assert(!replies && armed);tick();
  wire_command(IDENT_CMD_STATUS,&version,1);
  assert(replies==1 && !terminals && response[2]==IDENT_RS_LOW);
  mc_poll();assert(replies==1);
  motor.state.phase_current.ampere[0]=1.6f;tick();
  assert(!armed && status().stage==IDENT_FAILED && status().error==IDENT_CURRENT);
  /* Full TX queue delays polling. A new request must not overwrite the result. */
  wire_command(IDENT_CMD_CONTROL,start,2);
  assert(response[1]==ERR_CALIBRATING && !armed);
  mc_poll();
  assert(response[1]==ERR_FAIL && response[2]==IDENT_FAILED && response[3]==IDENT_CURRENT);
  unsigned count=terminals;
  for(unsigned i=0;i<5;i++)mc_poll();
  assert(terminals==count);
  wire_command(IDENT_CMD_CONTROL,start,2);assert(armed);
  mc_disable();mc_poll();
  assert(response[1]==ERR_CANCELLED && response[2]==IDENT_CANCELLED && !armed);
  wire_command(IDENT_CMD_CONTROL,start,2);assert(armed);
  motor.fault.latched=FAULT_SW_OVERCURRENT;foc_on_fault_latched(&motor);
  motor.fault.latched=0; /* Clearing a later fault must not rewrite the terminal snapshot. */
  mc_poll();
  assert(response[1]==ERR_FAULT_LATCHED && response[3]==IDENT_EXTERNAL);
}
static void fsm_requests_and_exit(void) {
  reset();motor.config.param.electrical_align_valid=false;
  assert(mc_start_calibration(MC_CAL_RSLS)!=ERR_NONE);
  assert(motor.fsm==STATE_IDLE && !armed && !foc_ident_active(&motor));
  motor.config.param.electrical_align_valid=true;
  assert(mc_start_calibration(MC_CAL_RSLS)==ERR_NONE);
  assert(motor.fsm==STATE_IDENTIFICATION && armed && foc_ident_active(&motor));
  tick();assert(writes==1); /* FSM alone advances exactly one output per tick. */
  motor.ctrl_mode=CTRL_MODE_CST;
  foc_fsm_request_running(&motor); /* Public enable admission rejects calibration. */
  assert(motor.fsm==STATE_IDENTIFICATION);
  foc_fsm_next_state(&motor,STATE_RUNNING);
  assert(motor.fsm==STATE_RUNNING && armed && foc_ident_active(&motor));
  assert(status().stage==IDENT_RS_LOW && writes==1); /* Pure setter. */
  tick(); /* Exit releases calibration; unprepared RUNNING cannot enable output. */
  assert(motor.fsm==STATE_IDLE && !armed && !foc_ident_active(&motor));
  assert(status().stage==IDENT_CANCELLED && writes==1);
  foc_fsm_next_state(&motor,STATE_IDLE);tick();assert(!armed);
  assert(mc_start_calibration(MC_CAL_FLUX)==ERR_NONE);
  assert(motor.fsm==STATE_IDENTIFICATION && armed);
  tick();assert(writes==2);
  foc_fsm_next_state(&motor,STATE_IDLE);
  assert(armed && foc_ident_active(&motor));
  /* The requested state can be IDLE before ISR exit releases the job. */
  assert(mc_start_electrical_alignment(CAL_ELEC_ALIGN_UD)==ERR_CALIBRATING);
  tick();assert(!armed && status().stage==IDENT_CANCELLED);
  /* A raw calibration state assignment cannot create/arm a measurement. */
  foc_fsm_next_state(&motor,STATE_IDENTIFICATION);tick();
  assert(motor.fsm==STATE_IDLE && !armed && writes==2);
  /* Invalid requests and same-state requests also have no lifecycle effects. */
  foc_fsm_next_state(&motor,(fsm_state_t)-1);
  foc_fsm_next_state(&motor,STATE_MAX);
  assert(motor.fsm==STATE_IDLE);

}
static void fsm_rsls_to_flux(ident_motion_kind_t motion) {
  float id=0,iq=0;
  reset();assert(mc_start_calibration(MC_CAL_SEQUENCE)==ERR_NONE);
  for(unsigned k=0;k<100000 && status().stage < IDENT_SPIN;k++) {
    float alpha,beta;applied_voltage(&alpha,&beta);
    float sn=sinf(.4f),cs=cosf(.4f),vd=alpha*cs+beta*sn,vq=-alpha*sn+beta*cs;
    id=vd/1.5f+(id-vd/1.5f)*expf(-1.5f*.00005f/.0012f);
    iq=vq/1.5f+(iq-vq/1.5f)*expf(-1.5f*.00005f/.0018f);
    motor.state.i_d=id;motor.state.i_q=iq;
    motor.state.phase_current.ampere[0]=sqrtf(id*id+iq*iq);
    tick();
    assert(motor.fsm==STATE_IDENTIFICATION);
    if (motion && status().stage==IDENT_LD) {
      unsigned before=writes;
      if (motion==IDENT_MOTION_STATIC_TRAVEL) motor.state.shaft.position_rad=.025f;
      else motor.state.shaft.velocity_rad_s=motion==IDENT_MOTION_STATIC_SPEED ? 1.25f : 30.f;
      if (motion==IDENT_MOTION_STATIC_SPEED) {
        for (unsigned i=0;i<39u;i++) {
          tick();
          assert(armed && motor.fsm==STATE_IDENTIFICATION);
        }
        assert(writes==before+39u);
        before=writes;
      }
      tick();
      foc_ident_status_t failed=status();
      float value=motion==IDENT_MOTION_STATIC_TRAVEL ? .125f :
                  motion==IDENT_MOTION_STATIC_SPEED ? 1.25f : 30.f;
      assert(!armed && writes==before && motor.fsm==STATE_IDLE);
      assert(failed.stage==IDENT_FAILED && failed.error==IDENT_MOTION);
      assert(failed.diagnostic.failed_stage==IDENT_LD && failed.diagnostic.motion_kind==motion);
      assert(fabsf(failed.diagnostic.motion_value-value)<.00001f);
      assert(fabsf(failed.result.rs-1.5f)<.03f && !failed.result.valid);
      uint8_t version=1;
      wire_command(IDENT_CMD_STATUS,&version,1);
      assert(response[2]==IDENT_FAILED && response[3]==IDENT_MOTION &&
             response[4]==0 && response[5]==IDENT_LD && response[40]==motion && response[41]==1);
      uint32_t bits=(uint32_t)response[42]<<24|(uint32_t)response[43]<<16|
                    (uint32_t)response[44]<<8|response[45];
      float decoded;memcpy(&decoded,&bits,4);
      assert(decoded==failed.diagnostic.motion_value);
      wire_command(IDENT_CMD_APPLY,&version,1);
      assert(response[1]==ERR_STATE && motor.config.param.phase_resistance==9);
      return;
    }
  }
  assert(foc_ident_active(&motor) && armed);
  assert(status().stage==IDENT_SPIN);
  unsigned before=writes;tick();assert(writes==before+1);
  mc_stop_identification();assert(motor.fsm==STATE_IDLE && !armed);
}
static void waking_ticks(void) {
  for (unsigned i=0;i<100;i++) tick();
  assert(writes==0 && foc_ident_active(&motor) && status().elapsed_ms==0);
}
static void waking_stop(void) { waking_ticks();mc_stop_identification(); }
static void waking_fault(void) {
  waking_ticks();motor.fault.latched=FAULT_GATE_DRIVER;foc_on_fault_latched(&motor);
}
static void waking_other_request(void) {
  waking_ticks();foc_fsm_next_state(&motor,STATE_ELECTRICAL_ALIGNMENT);
}
static void startup_interleavings(void) {
  reset();during_arm=waking_ticks;
  assert(mc_start_calibration(MC_CAL_SEQUENCE)==ERR_NONE);
  tick();assert(writes==1 && status().stage==IDENT_RS_LOW);
  reset();during_arm=waking_ticks;
  assert(mc_start_calibration(MC_CAL_FLUX)==ERR_NONE);
  tick();assert(writes==1 && motor.fsm==STATE_IDENTIFICATION);
  reset();during_arm=waking_stop;
  assert(mc_start_calibration(MC_CAL_SEQUENCE)==ERR_STATE);
  assert(!armed && !writes && !foc_ident_active(&motor) && motor.fsm==STATE_IDLE);
  assert(status().stage==IDENT_CANCELLED);
  reset();during_arm=waking_fault;
  assert(mc_start_calibration(MC_CAL_SEQUENCE)==ERR_FAULT_LATCHED);
  assert(!armed && !writes && motor.fsm==STATE_FAULT && status().error==IDENT_EXTERNAL);
  reset();during_arm=waking_other_request;
  assert(mc_start_calibration(MC_CAL_SEQUENCE)==ERR_STATE);
  assert(!armed && !writes && motor.fsm==STATE_ELECTRICAL_ALIGNMENT);
  /* Abort notifications cannot rewrite an independently requested target. */
  reset();assert(mc_start_calibration(MC_CAL_SEQUENCE)==ERR_NONE);
  tick();foc_fsm_next_state(&motor,STATE_FAULT);motor_shutdown(&motor);
  assert(motor.fsm==STATE_FAULT && !armed);tick();assert(motor.fsm==STATE_FAULT);
  /* Several requests before a tick: only the last state is entered. */
  reset();assert(mc_start_calibration(MC_CAL_SEQUENCE)==ERR_NONE);
  mc_stop_identification();
  assert(mc_start_calibration(MC_CAL_FLUX)==ERR_NONE);
  tick();assert(writes==1 && motor.fsm==STATE_IDENTIFICATION);
  mc_stop_identification();
}
static void single_cleanup(void) {
  reset();assert(mc_start_calibration(MC_CAL_SEQUENCE)==ERR_NONE);tick();
  mc_stop_calibration();assert(disarm_calls==1 && releases==1 && motor.fsm==STATE_IDLE);
  mc_stop_calibration();mc_stop_identification();
  assert(disarm_calls==1 && releases==1); /* Repeated commands do no extra work. */
  tick();assert(disarm_calls==2 && releases==1); /* Generic IDLE safety entry only. */
  assert(status().stage==IDENT_CANCELLED);
  /* Inactive identification stop cannot touch RUNNING, including sweep. */
  motor.fsm=STATE_RUNNING;armed=1;mc_stop_identification();mc_stop_calibration();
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
  foc_on_fault_latched(&motor);mc_stop_identification();tick();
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
  foc_fsm_next_state(&motor,STATE_IDENTIFICATION);tick();
  assert(!armed && runtime.run_enable==MOTOR_RUN_OFF && motor.fsm==STATE_IDLE);
}
int main(void) { lifecycle();identification_and_wire(false);identification_and_wire(true);manual_restart();diagnostic_wire();full_rotation(0,false);
  for(unsigned phase=IDENT_LD;phase<=IDENT_FLUX_SAMPLE;phase++){full_rotation(phase,false);full_rotation(phase,true);}
  invalid_pwm();deferred_replies();fsm_requests_and_exit();
  fsm_rsls_to_flux(IDENT_MOTION_NONE);
  fsm_rsls_to_flux(IDENT_MOTION_SPEED_TRIP);
  fsm_rsls_to_flux(IDENT_MOTION_STATIC_TRAVEL);
  fsm_rsls_to_flux(IDENT_MOTION_STATIC_SPEED);
  startup_interleavings();single_cleanup();restart_between_states();
  puts("PASS identification lifecycle, PWM reconstruction, wire, apply, manual restart and FSM-owned dispatch/exit");return 0; }
