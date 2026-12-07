#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "control_mode.h"
#include "motor.h"
#include "foc_fsm.h"
#include "mc_interface.h"
#include "foc_fault.h"
#include "common.h"
/* Compile twice: production servo/calibration and sweep-only dispatch. */
#include "sweep/foc_sweep.h"
#include "identification/foc_identification.h"

static bool s_auto_align_pending;
static bool ident_running;
static unsigned ident_calls;
bool foc_ident_active(const motor_handle_t *m) { (void)m; return ident_running; }
bool foc_ident_run_isr(motor_handle_t *m) { (void)m; ++ident_calls; ident_running=false; return false; }
bool mc_kth71_cal_active(void) { return false; }
error_t foc_ident_prepare(motor_handle_t *m,ident_mode_t mode,const ident_config_t *cfg,bool use_existing_alignment) {
  (void)use_existing_alignment;
  (void)m; (void)mode; (void)cfg; assert(0); return ERR_NOT_IMPL;
}
bool foc_ident_begin(motor_handle_t *m) { (void)m;assert(0);return false; }
void foc_ident_on_disarm(motor_handle_t *m) { (void)m;ident_running=false; }
void foc_ident_status(foc_ident_status_t *s) { memset(s,0,sizeof(*s)); }
static unsigned irq_mask, arm_calls;
static bool in_isr, arm_fails;
static void (*during_arm)(void), (*after_arm)(void);
uint32_t __get_PRIMASK(void) { return irq_mask; }
void __disable_irq(void) { irq_mask=1; }
void __set_PRIMASK(uint32_t value) { irq_mask=value; }
void __DMB(void) {}
enum { MC_KTH71_CAL_PHASE_IDLE, MC_KTH71_CAL_PHASE_ANLC };
static struct { unsigned phase; } s_kth71_cal;
static unsigned encoder_stops;
static int KTH71_StopCalibration(void) { ++encoder_stops;return 0; }
static void mc_kth71_cal_reset(void) { s_kth71_cal.phase=MC_KTH71_CAL_PHASE_IDLE; }
#if FOC_SWEEP_ENABLED
motor_handle_t * volatile foc_sweep_owner;
static unsigned sweep_calls;
static bool sweep_finishes;
void foc_sweep_run_isr(motor_handle_t *m,motor_runtime_t *rt,uint32_t t,foc_sweep_current_fn step) {
  (void)t; ++sweep_calls;
  if(sweep_finishes) { foc_sweep_owner=NULL;motor_disarm(m);foc_fsm_next_state(m,STATE_IDLE);return; }
  step(m,rt,.125f);
}
#endif

bool cal_alignment_active(const motor_handle_t *m) { (void)m;return false; }
bool cal_alignment_step(motor_handle_t *m) { (void)m;return false; }
error_t cal_alignment_prepare(motor_handle_t *m,cal_elec_align_method_t method) { (void)m;(void)method;return ERR_NOT_IMPL; }
error_t cal_verification_prepare(motor_handle_t *m) { (void)m;return ERR_NOT_IMPL; }
bool cal_alignment_begin(motor_handle_t *m) { (void)m;return false; }
void cal_alignment_on_disarm(motor_handle_t *m) { (void)m; }
bool cal_alignment_result(cal_alignment_result_t *r) { (void)r;return false; }
bool cal_verification_sample(cal_verify_sample_t *s,bool consume) { (void)s;(void)consume;return false; }
bool cal_verification_result(cal_verify_result_t *r) { (void)r;return false; }

static motor_handle_t motor;
static motor_runtime_t runtime;
static unsigned armed,disarms,clears,sensed,executed;
static float applied_iq;
static unsigned reply_result,reply_len;
typedef struct { void *gate; bool armed; } motor_driver_t;
static unsigned pwm_stops,phase_off;
error_t pwm_hw_stop(void) { ++pwm_stops;return ERR_NONE; }
void gate_driver_set_all_phase_en(void *gate,bool enable) { assert(gate && !enable);++phase_off; }
void gate_driver_exit_sleep(void *gate) { (void)gate;assert(0); }
motor_handle_t *motor_get_handler(void) { return &motor; }
motor_runtime_t *motor_runtime(motor_handle_t *m) { return m==&motor ? &runtime:NULL; }
bool motor_is_armed(const motor_handle_t *m) { (void)m;return armed!=0; }
void motor_disarm(motor_handle_t *m) { runtime.run_enable=MOTOR_RUN_OFF; ++disarms;armed=0;m->out.pwm_enable=0;foc_fsm_on_disarm(m); }
void motor_shutdown(motor_handle_t *m) { motor_disarm(m); }
void motor_arm(motor_handle_t *m) {
  assert(!in_isr && !irq_mask);++arm_calls;
  if(during_arm) during_arm();
  armed=!arm_fails;m->out.pwm_enable=armed;
  if(after_arm) after_arm();
}
int motor_fault_is_latched(const motor_handle_t *m) { return m->fault.latched!=0; }
void motor_fault_raise(motor_handle_t *m,fault_t bits) { m->fault.latched|=bits; }
error_t foc_pid_clear(pid_state_t *p) { ++clears;p->last_integral=0;return ERR_NONE; }
#include "foc_sense.h"
static uint32_t test_ticks;
static bool sensed_outer;
static unsigned position_calls, speed_calls, current_calls;
uint32_t dwt_get_ticks(void) { test_ticks += 180u; return test_ticks; }
uint32_t dwt_ticks_to_us(uint32_t ticks) { return ticks / 180u; }
uint32_t dwt_elapsed_us(uint32_t start_ticks, uint32_t end_ticks) { return (end_ticks - start_ticks) / 180u; }
void foc_sense_update(motor_handle_t *m) {
  (void)m; ++sensed; test_ticks += 360u;
  if (runtime.profile_cst_outer) runtime.cst_shaft_spi_ticks = 360u;
}
uint32_t foc_sense_update_timed(motor_handle_t *m, foc_sense_marks_t *marks, bool outer_tick) {
  sensed_outer=outer_tick;
  if (!marks) {
    uint32_t start = test_ticks;
    foc_sense_update(m);
    test_ticks += 100u;
    runtime.foc_sense_update_us = dwt_elapsed_us(start, test_ticks);
    return test_ticks - start;
  }
  ++sensed;
  test_ticks += 2u * 180u;
  marks->current_end = test_ticks;
  runtime.cst_shaft_spi_ticks = 5u * 180u;
  test_ticks += 9u * 180u;
  marks->position_end = test_ticks;
  test_ticks += 3u * 180u;
  marks->encoder_end = test_ticks;
  test_ticks += 180u;
  test_ticks += 2u * 180u;
  return 0u;
}
static void check_sense_fields(void) {
  assert(runtime.foc_sense_update_us == 18u && runtime.foc_current_sense_us == 2u);
  assert(runtime.foc_encoder_update_us == 5u && runtime.foc_vel_loop_us == 3u);
  assert(runtime.foc_pos_loop_us == 4u);
}
void foc_current(motor_handle_t *m,motor_runtime_t *rt,float q) {
  assert(in_isr && armed && runtime.run_enable==MOTOR_RUN_READY);
  ++current_calls;applied_iq=q;executed=m->ctrl_mode; test_ticks += 820u; rt->foc_cur_loop_us=4u;
}
error_t foc_pid_calc(pid_state_t *pid,const pid_param_t *param,float target,float feedback,float *out) {
  (void)param; assert(sensed_outer);
  if (pid==&motor.position_pid) ++position_calls;
  else { assert(pid==&motor.velocity_pid); ++speed_calls; }
  *out=pid->last_output=target-feedback;
  return ERR_NONE;
}
static void foc_speed_open_control(motor_handle_t *m,float v) { (void)m;(void)v;executed=CTRL_MODE_SPEED_OPEN_LOOP; }
error_t mc_disable(void);
static void can_fd_custom_reply(unsigned cmd,const uint8_t *payload,unsigned len) { (void)cmd;reply_result=payload[0];reply_len=len; }
#define CAN_FD_CMD_CONTROL_MODE 0x41
#define CAN_FD_CMD_ENABLE 0x40
/* Exact API/dispatch/loop functions and protocol case extracted by the runner. */
#include "c06_impl.inc"
static void control_tick(motor_handle_t *m) {
  bool prior=in_isr;assert(!irq_mask);in_isr=true;foc_control_loop(m);in_isr=prior;
}

static void reset(void) {
  memset(&motor,0,sizeof motor);memset(&runtime,0,sizeof runtime);
  runtime.shaft_hard_overspeed_enabled=true;
  motor.current_offset_cal_done=true;motor.ctrl_mode=CTRL_MODE_SPEED;motor.fsm=STATE_IDLE;
  armed=disarms=clears=sensed=executed=0;reply_result=999;reply_len=0;
  irq_mask=arm_calls=encoder_stops=0;in_isr=arm_fails=false;during_arm=after_arm=NULL;
  s_kth71_cal.phase=MC_KTH71_CAL_PHASE_IDLE;
}
static void check_outer_ticks(control_mode_t mode) {
  reset(); motor.ctrl_mode=mode; assert(mc_enable()==ERR_NONE);
  runtime.outer_loop_skip=FW_FOC_OUTER_LOOP_DIV-1u; /* simulate idle phase before enable */
  position_calls=speed_calls=current_calls=0;
  float held=0;
  for (unsigned i=0;i<=2u*FW_FOC_OUTER_LOOP_DIV;++i) {
    motor.ref.speed_rad_s=motor.ref.position_rad=1.0f+i;
    motor.state.joint.position_rad=0.25f;
    motor.state.joint.velocity_rad_s=0.5f;
    bool due=i%FW_FOC_OUTER_LOOP_DIV==0u;
    if (due) held=1.0f+i-0.5f-(mode==CTRL_MODE_POSITION ? 0.25f : 0.0f);
    control_tick(&motor);
    assert(sensed_outer==due && applied_iq==held && current_calls==i+1u);
    assert(speed_calls==i/FW_FOC_OUTER_LOOP_DIV+1u);
    assert(position_calls==(mode==CTRL_MODE_POSITION ? speed_calls : 0u));
  }
  assert(mc_disable()==ERR_NONE && mc_enable()==ERR_NONE);
  motor.ref.speed_rad_s=motor.ref.position_rad=-4.0f;
  control_tick(&motor);
  assert(sensed_outer && applied_iq<0);
}
static bool expected(int mode) { return mode==CTRL_MODE_IDLE || mode==CTRL_MODE_TORQUE || mode==CTRL_MODE_CST || mode==CTRL_MODE_SPEED || mode==CTRL_MODE_POSITION || mode==CTRL_MODE_SPEED_OPEN_LOOP; }
static void wake_ticks(void) {
  unsigned currents=current_calls, ident=ident_calls;
  for(unsigned i=0;i<7;i++) control_tick(&motor);
  assert(current_calls==currents && ident_calls==ident && !executed);
}
static void stop_during_wake(void) { wake_ticks();assert(mc_disable()==ERR_NONE); }
static void fault_during_wake(void) {
  wake_ticks();motor.fault.latched=FAULT_GATE_DRIVER;foc_on_fault_latched(&motor);
}
static void disarm_during_wake(void) { wake_ticks();motor_disarm(&motor); }
static void request_during_wake(void) { wake_ticks();foc_fsm_next_state(&motor,STATE_ELECTRICAL_ALIGNMENT); }
static void foreground_boundary(void) {
  reset();motor.ctrl_mode=CTRL_MODE_CST;during_arm=wake_ticks;after_arm=wake_ticks;
  unsigned currents=current_calls;
  assert(mc_enable()==ERR_NONE && armed && runtime.run_enable==MOTOR_RUN_READY);
  assert(current_calls==currents && arm_calls==1 && !executed);
  assert(mc_enable()==ERR_NONE && arm_calls==1); /* Idempotent enable. */
  control_tick(&motor);assert(current_calls==currents+1 && sensed_outer);
  assert(mc_disable()==ERR_NONE && !armed && runtime.run_enable==MOTOR_RUN_OFF);
  currents=current_calls;control_tick(&motor);assert(current_calls==currents);
  /* An external disarm can never cause an ISR wake-up or output restart. */
  reset();motor.ctrl_mode=CTRL_MODE_CST;assert(mc_enable()==ERR_NONE);
  motor_disarm(&motor);currents=current_calls;control_tick(&motor);
  assert(arm_calls==1 && !armed && motor.fsm==STATE_IDLE && current_calls==currents);
  reset();during_arm=stop_during_wake;
  assert(mc_enable()==ERR_STATE && !armed && motor.fsm==STATE_IDLE && !executed);
  reset();during_arm=fault_during_wake;
  assert(mc_enable()==ERR_FAULT_LATCHED && !armed && motor.fsm==STATE_FAULT && !executed);
  reset();during_arm=disarm_during_wake;after_arm=wake_ticks;
  assert(mc_enable()==ERR_STATE && !armed && motor.fsm==STATE_IDLE && !executed);
  reset();during_arm=request_during_wake;
  assert(mc_enable()==ERR_STATE && !armed && motor.fsm==STATE_ELECTRICAL_ALIGNMENT);
  reset();arm_fails=true;
  assert(mc_enable()==ERR_STATE && !armed && motor.fsm==STATE_IDLE);
  reset();foc_fsm_next_state(&motor,STATE_RUNNING);control_tick(&motor);
  assert(!arm_calls && !armed && !executed && motor.fsm==STATE_IDLE);
  reset();s_kth71_cal.phase=MC_KTH71_CAL_PHASE_ANLC;
  assert(mc_disable()==ERR_NONE && encoder_stops==1 && !s_kth71_cal.phase && !sensed);
  reset();motor.ctrl_mode=CTRL_MODE_CST;assert(mc_enable()==ERR_NONE);
  currents=current_calls;motor.fault.latched=FAULT_GATE_DRIVER;control_tick(&motor);
  assert(!armed && motor.fsm==STATE_FAULT && current_calls==currents);
#if FOC_SWEEP_ENABLED
  reset();motor.ctrl_mode=CTRL_MODE_CST;assert(mc_enable()==ERR_NONE);
  foc_sweep_owner=&motor;sweep_finishes=true;currents=current_calls;
  control_tick(&motor);assert(motor.fsm==STATE_IDLE && !armed && current_calls==currents);
  control_tick(&motor);assert(current_calls==currents && sweep_calls==1);
  sweep_finishes=false;sweep_calls=0;
#endif
  puts("PASS foreground enable/stop: no ISR arm, wake/stop/fault interleavings, first outer tick, no implicit restart");
}
int main(void) {
  int mode; uint8_t wire;
  foreground_boundary();
#if FOC_SWEEP_ENABLED
  (void)wire;
  for(mode=-2;mode<=255;++mode) {
    reset();
    bool supported=expected(mode);
    assert(control_mode_is_supported((control_mode_t)mode)==supported);
    assert(mc_set_ctrl_mode((control_mode_t)mode)==(supported?ERR_NONE:ERR_CTRL_MODE));
  }
  reset();foc_fsm_init(&motor);assert(motor.ctrl_mode==CTRL_MODE_SPEED_OPEN_LOOP);
  assert(mc_set_ctrl_mode(CTRL_MODE_CST)==ERR_NONE);
  assert(mc_enable()==ERR_NONE);
  motor.ref.iq=7;motor.ref.speed_rad_s=100;motor.ref.position_rad=200;
  position_calls=speed_calls=current_calls=0;
  control_tick(&motor);
  assert(armed && current_calls==1 && applied_iq==0 && !position_calls && !speed_calls);
  foc_sweep_owner=&motor;
  control_tick(&motor);
  assert(sweep_calls==1 && current_calls==2 && applied_iq==.125f && !position_calls && !speed_calls);
  foc_sweep_owner=NULL;
  assert(mc_disable()==ERR_NONE);
  assert(mc_set_ctrl_mode(CTRL_MODE_POSITION)==ERR_NONE);
  assert(mc_enable()==ERR_NONE);control_tick(&motor);
  assert(armed && current_calls==3 && applied_iq==0 && !position_calls && !speed_calls);
  assert(mc_disable()==ERR_NONE);
  motor.fsm=STATE_IDENTIFICATION;ident_running=true;
  control_tick(&motor);
  assert(ident_calls==1 && motor.fsm==STATE_IDLE && current_calls==3);
  puts("PASS sweep dispatch: unchanged mode API, zero-current wait, exclusive sweep, independent calibration");
  return 0;
#else
  reset();motor.fsm=STATE_IDENTIFICATION;ident_running=true;
  position_calls=speed_calls=current_calls=0;
  control_tick(&motor);
  assert(ident_calls==1 && motor.fsm==STATE_IDLE && !position_calls && !speed_calls && !current_calls);
  assert(mc_enable()==ERR_NONE);control_tick(&motor);assert(current_calls==1 && speed_calls==1);
  check_outer_ticks(CTRL_MODE_SPEED); check_outer_ticks(CTRL_MODE_POSITION);
  for(mode=-2;mode<=255;++mode) {
    reset();
    assert(control_mode_is_supported((control_mode_t)mode)==expected(mode));
    assert(control_mode_needs_pwm((control_mode_t)mode)==(expected(mode)&&mode!=CTRL_MODE_IDLE));
    assert(mc_set_ctrl_mode((control_mode_t)mode)==(expected(mode)?ERR_NONE:ERR_CTRL_MODE));
    if(!expected(mode)) assert(motor.ctrl_mode==CTRL_MODE_SPEED && clears==0);
  }
  reset(); motor.fsm=STATE_RUNNING;
  assert(mc_set_ctrl_mode(CTRL_MODE_POSITION)==ERR_STATE && motor.ctrl_mode==CTRL_MODE_SPEED);
  reset(); armed=1; assert(mc_set_ctrl_mode(CTRL_MODE_TORQUE)==ERR_STATE);
  reset(); motor.fsm=STATE_ELECTRICAL_ALIGNMENT; assert(mc_set_ctrl_mode(CTRL_MODE_SPEED)==ERR_CALIBRATING);
  reset(); motor.fault.latched=FAULT_PARAM;assert(mc_set_ctrl_mode(CTRL_MODE_SPEED)==ERR_FAULT_LATCHED);
  reset(); assert(mc_set_ctrl_mode(CTRL_MODE_POSITION)==ERR_NONE && clears==4);
  reset(); motor.fsm=STATE_RUNNING;armed=1;runtime.run_enable=MOTOR_RUN_READY;assert(mc_set_ctrl_mode(CTRL_MODE_IDLE)==ERR_NONE && !armed && motor.fsm==STATE_IDLE);
  for(mode=1;mode<=255;++mode) {
    reset();motor.ctrl_mode=(control_mode_t)mode;
    { error_t result=mc_enable(); if(result!=(expected(mode)?ERR_NONE:ERR_CTRL_MODE)) { printf("mode=%d result=%d state=%d done=%d\n",mode,result,motor.fsm,motor.current_offset_cal_done);fflush(stdout); } assert(result==(expected(mode)?ERR_NONE:ERR_CTRL_MODE)); }
    if(!expected(mode)) {foc_fsm_request_running(&motor);assert(motor.fsm==STATE_IDLE);}
  }
  for(mode=0;mode<=255;++mode) {
    reset();motor.ctrl_mode=(control_mode_t)mode;motor.fsm=STATE_RUNNING;armed=1;runtime.run_enable=MOTOR_RUN_READY;
    control_tick(&motor);
    if(!expected(mode)) assert(!armed && motor.fsm==STATE_FAULT && (motor.fault.latched&FAULT_PARAM) && !sensed && !executed);
    else if(mode==CTRL_MODE_IDLE) assert(!armed && motor.fsm==STATE_IDLE && !executed);
    else assert(executed==(unsigned)mode && sensed==1);
  }
  reset();motor.ctrl_mode=CTRL_MODE_MIT;motor.fsm=STATE_RUNNING;armed=1;runtime.run_enable=MOTOR_RUN_READY;
  foc_fsm_loop(&motor,true,dwt_get_ticks());assert(!armed && motor.fsm==STATE_FAULT && motor.fault.latched);
  for(mode=0;mode<=255;++mode) {
    reset();wire=(uint8_t)mode;test_protocol_mode(&wire,1);
    assert(reply_len==1 && reply_result==(unsigned)(expected(mode)?ERR_NONE:ERR_CTRL_MODE));
  }
  reset(); wire=1; test_protocol_enable(&wire,1); assert(reply_len==1 && reply_result==ERR_NONE);
  reset(); wire=1; motor.fault.latched=FAULT_PARAM; test_protocol_enable(&wire,1); assert(reply_result==ERR_FAULT_LATCHED);
  reset(); wire=2; test_protocol_enable(&wire,1); assert(reply_result==ERR_PARAM);
  reset(); test_protocol_enable(NULL,0); assert(reply_result==ERR_PARAM);
  reset(); wire=0; armed=1; test_protocol_enable(&wire,1); assert(reply_result==ERR_NONE && !armed);
  for (mode=0;mode<=1000;++mode) {
    float speed=(float)mode/10.0f;
    float q=speed_limit_soft_iq(1.0f,speed,100.0f);
    assert(q>=0.0f && q<=1.00001f);
    assert(speed_limit_soft_iq(-1.0f,-speed,100.0f)>=-1.00001f);
  }
  reset();test_protocol_mode(NULL,0);assert(reply_result==ERR_PARAM);
  reset();motor.fsm=STATE_RUNNING;wire=CTRL_MODE_POSITION;test_protocol_mode(&wire,1);assert(reply_result==ERR_STATE);
  { motor_driver_t driver={(void*)1,true};motor_driver_disarm(&driver);assert(!driver.armed && pwm_stops==1 && phase_off==1); }
  /* Actual control-loop cutoff must precede all supported mode dispatch. */
  for(mode=1;mode<CTRL_MODE_RESERVED;++mode) if(expected(mode)) {
    int sign;
    for(sign=-1;sign<=1;sign+=2) {
      reset(); motor.ctrl_mode=(control_mode_t)mode;motor.fsm=STATE_RUNNING;armed=1;runtime.run_enable=MOTOR_RUN_READY;
      motor.state.shaft.velocity_rad_s=sign*MAX_VELOCITY_RAD_S;
      control_tick(&motor);
      assert(!armed && !executed && motor.fsm==STATE_FAULT);
      if (mode == CTRL_MODE_CST && FOC_PROFILE_CST_OUTER == 1)
      {
        assert(!runtime.profile_cst_outer && runtime.foc_control_loop_us == 20u && runtime.foc_ctrl_loop_us == 0u && runtime.foc_cur_loop_us == 0u);
        check_sense_fields();
      }
      assert(motor.fault.latched & FAULT_OVER_SPEED);
      assert(mc_enable()==ERR_FAULT_LATCHED);
    }
  }
  reset();motor.fsm=STATE_RUNNING;armed=1;runtime.run_enable=MOTOR_RUN_READY;
  motor.state.shaft.velocity_rad_s=MAX_VELOCITY_RAD_S-1.0f;
  control_tick(&motor);assert(armed && executed==CTRL_MODE_SPEED && !motor.fault.latched);
  reset();motor.ctrl_mode=CTRL_MODE_TORQUE;motor.fsm=STATE_RUNNING;armed=1;runtime.run_enable=MOTOR_RUN_READY;
  runtime.current_soft_speed_rad_s=100.0f;motor.ref.iq=2.0f;motor.config.limits.iq_limit=1.0f;
  motor.state.shaft.velocity_rad_s=95.0f;control_tick(&motor);
  assert(fabsf(applied_iq-0.5f)<0.0001f && runtime.current_speed_limited);
  motor.state.shaft.velocity_rad_s=100.0f;control_tick(&motor);assert(applied_iq==0);
  motor.ref.iq=-2.0f;control_tick(&motor);assert(applied_iq==-1.0f && !runtime.current_speed_limited);
  motor.state.shaft.velocity_rad_s=-95.0f;control_tick(&motor);assert(fabsf(applied_iq+0.5f)<0.0001f);
  reset();motor.ctrl_mode=CTRL_MODE_TORQUE;motor.fsm=STATE_RUNNING;armed=1;runtime.run_enable=MOTOR_RUN_READY;
  runtime.shaft_hard_overspeed_enabled=false;
  motor.state.shaft.velocity_rad_s=-MAX_VELOCITY_RAD_S;control_tick(&motor);
  assert(armed && !(motor.fault.latched&FAULT_OVER_SPEED));
  runtime.shaft_hard_overspeed_enabled=true;
  motor.state.shaft.velocity_rad_s=-MAX_VELOCITY_RAD_S;control_tick(&motor);
  assert(!armed && (motor.fault.latched&FAULT_OVER_SPEED));
  /* CST: latest target, held between updates; identical limits, no outer PID. */
  reset();motor.ctrl_mode=CTRL_MODE_CST;motor.fsm=STATE_RUNNING;armed=1;runtime.run_enable=MOTOR_RUN_READY;
  runtime.current_soft_speed_rad_s=100.0f;motor.config.limits.iq_limit=1.0f;
  test_ticks = 0xFFFFFF00u; /* The stage sequence crosses the DWT wrap. */
  can_fd_custom_apply_curr(&motor,200);control_tick(&motor);
  assert(executed==CTRL_MODE_CST && applied_iq==.2f);
  assert(!runtime.profile_cst_outer);
  if (FOC_PROFILE_CST_OUTER == 1)
  {
    check_sense_fields();
    assert(runtime.foc_control_loop_us == 26u && runtime.foc_ctrl_loop_us == 5u && runtime.foc_cur_loop_us == 4u);
    motor.state.shaft.velocity_rad_s=MAX_VELOCITY_RAD_S;
    control_tick(&motor);
    assert(motor.fsm == STATE_FAULT);
    check_sense_fields();
    reset(); motor.ctrl_mode=CTRL_MODE_CST; motor.fsm=STATE_RUNNING; armed=1;runtime.run_enable=MOTOR_RUN_READY;
    runtime.current_soft_speed_rad_s=100.0f; motor.config.limits.iq_limit=1.0f;
  }
  else
  {
    /* Profiling disabled in current firmware: no control-stage clock reads. */
    assert(runtime.foc_ctrl_loop_us == 0u && runtime.foc_control_loop_us == 8u);
    assert(runtime.foc_sense_update_us == 2u && runtime.foc_vel_loop_us == 0u);
    assert(sensed_outer && runtime.foc_pos_loop_us == 0u);
    control_tick(&motor);
    assert(runtime.foc_pos_loop_us == 0u && sensed_outer == (FW_FOC_OUTER_LOOP_DIV == 1u));
    assert(runtime.foc_vel_loop_us == 0u);
  }
  can_fd_custom_apply_curr(&motor,-300);control_tick(&motor);assert(applied_iq==-.3f);
  control_tick(&motor);assert(applied_iq==-.3f);
  motor.ref.iq=2.0f;motor.state.shaft.velocity_rad_s=95.0f;control_tick(&motor);
  assert(fabsf(applied_iq-.5f)<.0001f && runtime.current_speed_limited && motor.ref.iq==2.0f);
  motor.ref.iq=-2.0f;control_tick(&motor);assert(applied_iq==-1.0f && !runtime.current_speed_limited);
  assert(mc_set_ctrl_mode(CTRL_MODE_TORQUE)==ERR_STATE);
  assert(mc_disable()==ERR_NONE && !armed);
  assert(mc_set_ctrl_mode(CTRL_MODE_TORQUE)==ERR_NONE);
  puts("PASS CST: latest/hold/reverse, current clamp, soft limit, braking, preserved reference and mode switch guard");
  puts("PASS speed limits: bidirectional hard cutoff, all modes, latch, soft taper, braking and disabled soft");
  puts("PASS C06: exhaustive mode admission/enable/dispatch, active/calibration/fault guards, PID reset, stale-output shutdown and CAN status");
  return 0;
#endif
}
