#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "can_fd_custom.h"
#include "mc_interface.h"
#include "foc_fsm.h"
#include "motor.h"
#include "can_fd_custom_codec.h"
#include "foc_calibration.h"
#include "identification/foc_identification.h"
#include "sweep/sweep_protocol.h"

static motor_handle_t motor;
static motor_runtime_t runtime;
static bool armed;
void foc_sense_poll_vbus(motor_handle_t *m) { (void)m; }
void mc_kth71_cal_service(void) {}
void motor_fault_protect(motor_handle_t *m) { (void)m; }

static unsigned mask;
motor_handle_t *motor_get_handler(void) {return &motor;}
motor_runtime_t *motor_runtime(motor_handle_t *m) {return m==&motor?&runtime:NULL;}
uint32_t __get_PRIMASK(void) {return mask;}
void __disable_irq(void) {mask=1;}
void __set_PRIMASK(uint32_t value) {mask=value;}
void __DMB(void) {}
bool motor_is_armed(const motor_handle_t *m) {(void)m;return armed;}
void motor_arm(motor_handle_t *m) {assert(!mask);armed=true;m->out.pwm_enable=1;}
void motor_disarm(motor_handle_t *m) {armed=false;m->out.pwm_enable=0;foc_fsm_on_disarm(m);}
void motor_shutdown(motor_handle_t *m) {motor_disarm(m);}
int motor_fault_is_latched(const motor_handle_t *m) {return m->fault.latched!=0;}
void motor_fault_raise(motor_handle_t *m,fault_t f) {m->fault.latched|=f;}
error_t foc_pid_clear(pid_state_t *pid) {(void)pid;return ERR_NONE;}
bool mc_kth71_cal_active(void) {return false;}
void foc_run_running(motor_handle_t *m,bool outer,uint32_t ticks) {(void)m;(void)outer;(void)ticks;}

static motor_handle_t *s_motor=&motor;
static uint16_t s_node_id=7, s_report_clock;
static uint32_t s_report_elapsed, s_report_interval_us;
static uint8_t s_debug_mask;
static bool s_request_unicast;
#define REPLY_QUEUE_DEPTH 16u
static struct {uint16_t id;uint8_t cmd,len,data[62];} s_replies[REPLY_QUEUE_DEPTH];
static uint8_t s_reply_head,s_reply_tail,s_reply_count;
static uint32_t s_reply_drops;
static bool available,active,done,vsample;
static uint8_t kind;
static error_t admission;
static unsigned starts,counts[256],last_len[256];
static uint8_t delivered[256][62],order[256];
static unsigned sent;
static cal_alignment_result_t alignment;
static cal_verify_result_t verification;
static foc_ident_status_t identification;

static bool can_fd_custom_send_frame(uint32_t id,uint8_t cmd,const uint8_t *p,uint8_t n) {
  if(!available)return false;
  assert(id==7 && n<=62 && sent<256);
  counts[cmd]++;last_len[cmd]=n;memcpy(delivered[cmd],p,n);order[sent++]=cmd;return true;
}
static void can_fd_custom_reply(uint8_t,const uint8_t *,uint8_t);
static void calibration_command(uint8_t,const uint8_t *,uint8_t);
static void handle_identification(motor_handle_t *,uint8_t,const uint8_t *,uint8_t);
static void can_fd_custom_handle_command(uint8_t cmd,const uint8_t *p,uint8_t n) {
  if(cmd>=IDENT_CMD_CONTROL && cmd<=IDENT_CMD_APPLY) {handle_identification(s_motor,cmd,p,n);return;}
  if(cmd==CAN_FD_CMD_ENABLE && n && p[0]==0) {(void)mc_disable();return;}
  calibration_command(cmd,p,n);
}
static bool can_fd_iap_is_active(void) {return false;}
static void can_fd_iap_on_rx(const comm_frame_t *f) {(void)f;}
static void can_fd_iap_poll(void) {}
static void can_fd_debug_clock(void) {}
static void can_fd_debug_poll(void) {}
static void can_fd_custom_period_report(void) {}
uint32_t dwt_get_ticks_us(void) {return 0;}
#define board_time_us dwt_get_ticks_us

static error_t start(uint8_t cmd) {
  ++starts;if(admission)return admission;
  if(active)return ERR_STATE;
  active=true;done=false;vsample=false;kind=cmd;
  memset(&alignment,0,sizeof(alignment));memset(&verification,0,sizeof(verification));
  memset(&identification,0,sizeof(identification));identification.stage=IDENT_RS_LOW;
  return ERR_NONE;
}
error_t cal_alignment_prepare(motor_handle_t *m,cal_elec_align_method_t method) {
  (void)m;if((unsigned)method>4)return ERR_PARAM;return start(CAN_FD_CMD_ALIGN_ELECTRIC_ANGLE);
}
error_t cal_verification_prepare(motor_handle_t *m) {(void)m;return start(CAN_FD_CMD_VERIFY_ELECTRICAL);}
error_t foc_ident_prepare(motor_handle_t *m,ident_mode_t mode,const ident_config_t *cfg,bool use_existing_alignment) {
  (void)use_existing_alignment;
  (void)m;(void)mode;(void)cfg;return start(IDENT_CMD_CONTROL);
}
bool foc_ident_begin(motor_handle_t *m) {(void)m;return active&&armed;}
bool cal_alignment_begin(motor_handle_t *m) {(void)m;return active&&armed;}
bool cal_alignment_step(motor_handle_t *m) {(void)m;return active;}
bool foc_ident_run_isr(motor_handle_t *m) {(void)m;return active;}
void cal_alignment_on_disarm(motor_handle_t *m) {
  (void)m;assert(!armed);if(!active||kind==IDENT_CMD_CONTROL)return;
  if(!done)alignment.error=verification.error=ERR_CANCELLED;
  active=false;done=true;
}
void foc_ident_on_disarm(motor_handle_t *m) {
  (void)m;assert(!armed);if(!active||kind!=IDENT_CMD_CONTROL)return;
  if(!done){identification.stage=IDENT_CANCELLED;identification.completion_error=ERR_CANCELLED;}
  active=false;done=true;
}
error_t mc_disable(void) {
  motor_disarm(&motor);foc_fsm_next_state(&motor,STATE_IDLE);return ERR_NONE;
}
bool cal_alignment_active(const motor_handle_t *m) {(void)m;return active && kind!=IDENT_CMD_CONTROL;}
bool cal_alignment_result(cal_alignment_result_t *r) {
  if(!done || active || kind!=CAN_FD_CMD_ALIGN_ELECTRIC_ANGLE)return false;
  *r=alignment;return true;
}
bool cal_verification_sample(cal_verify_sample_t *s,bool consume) {
  if(!vsample)return false;
  if(s){memset(s,0,sizeof(*s));s->sequence=12;}
  if(consume)vsample=false;return true;
}
bool cal_verification_result(cal_verify_result_t *r) {
  if(!done || active || vsample || kind!=CAN_FD_CMD_VERIFY_ELECTRICAL)return false;
  *r=verification;return true;
}
bool foc_ident_active(const motor_handle_t *m) {(void)m;return active && kind==IDENT_CMD_CONTROL;}
void foc_ident_status(foc_ident_status_t *s) {*s=identification;}
error_t foc_ident_apply(motor_handle_t *m) {(void)m;return active?ERR_STATE:ERR_NONE;}

#include "mc_protocol_requests.inc"
#include "calibration_transport.inc"
static void frontend(void) {can_fd_custom_poll();mc_poll();}

static void rx(uint16_t node,uint8_t cmd,const uint8_t *p,uint8_t n) {
  uint8_t buf[64]={23,0};buf[1]=cmd;if(n)memcpy(buf+2,p,n);
  comm_frame_t f={node,(uint8_t)(n+2),false,buf};can_fd_custom_on_rx(&f);
}
static void request(uint8_t cmd) {
  static const uint8_t align[]={0},verify[]={1,0x12,0x34},ident[]={1,1};
  rx(7,cmd,cmd==0xAB?align:cmd==0xB1?verify:ident,cmd==0xAB?1:cmd==0xB1?3:2);
}
static void reset(void) {
  s_calibration_reply.notify=NULL;
  foc_fsm_init(&motor);active=done=vsample=armed=false;kind=0;admission=ERR_NONE;
  s_reply_head=s_reply_tail=s_reply_count=0;s_reply_drops=starts=sent=0;
  memset(counts,0,sizeof(counts));available=true;s_request_unicast=false;
}
static void fill(void) {
  uint8_t p=1;available=false;
  while(s_reply_count<REPLY_QUEUE_DEPTH)can_fd_custom_queue_reply(0x47,&p,1);
}
static void drain(void) {available=true;while(s_reply_count)can_fd_custom_flush_reply();}
static void complete(error_t error) {
  done=true;alignment.error=verification.error=error;
  identification.stage=error==ERR_NONE?IDENT_DONE:IDENT_FAILED;
  identification.completion_error=error;
  motor_disarm(&motor);foc_fsm_next_state(&motor,STATE_IDLE);
}
static void lifecycle(void) {
  const uint8_t commands[]={0xAB,0xB1,0xC0};
  for(unsigned i=0;i<3;++i) {
    reset();uint8_t cmd=commands[i];request(cmd);
    assert(starts==1 && active && counts[cmd]==0 && counts[0x7E]==1);
    frontend();assert(counts[cmd]==0);
    /* Neither active nor completed-but-unreplied jobs can be overwritten. */
    for(unsigned j=0;j<3;++j)request(commands[j]);assert(starts==1);
    assert(mc_start_electrical_alignment(CAL_ELEC_ALIGN_UD)==ERR_CALIBRATING);
    assert(mc_start_calibration(MC_CAL_SEQUENCE)==ERR_CALIBRATING);
    complete(ERR_NONE);
    assert(mc_start_electrical_verification()==ERR_CALIBRATING);
    assert(mc_start_calibration(MC_CAL_RSLS)==ERR_CALIBRATING);
    for(unsigned j=0;j<3;++j)request(commands[j]);assert(starts==1);
    unsigned n=counts[cmd];
    /* RX never pumps completion, including unrelated unicast/broadcast traffic. */
    rx(7,0x53,NULL,0);rx(0,0x53,NULL,0);assert(counts[cmd]==n);
    frontend();assert(counts[cmd]==n+1 && !s_request_unicast);
    assert(delivered[cmd][cmd==0xAB?0:1]==ERR_NONE);
    for(unsigned k=0;k<5;++k)frontend();assert(counts[cmd]==n+1);
    request(cmd);assert(starts==2 && active);
    complete(ERR_FAULT_LATCHED);frontend();
    assert(delivered[cmd][cmd==0xAB?0:1]==ERR_FAULT_LATCHED);
    admission=ERR_FAULT_LATCHED;request(cmd);assert(starts==3);
    n=counts[cmd];frontend();assert(counts[cmd]==n);
    if(cmd==0xAB)assert(delivered[cmd][61]==0);
  }
  puts("PASS one reply transaction: duplicate/cross-start matrix, post-completion guard, foreground-only delivery, fault, restart");
}
static void queue_and_wire(void) {
  reset();request(0xAB);fill();complete(ERR_NONE);
  alignment.direction=-1;alignment.flags=15;alignment.offset_rad=2.5f;
  alignment.diagnostic.valid=1;alignment.diagnostic.peak_phase=6;
  alignment.diagnostic.fault=FAULT_SW_OVERCURRENT;alignment.diagnostic.current[1]=-1.5f;
  alignment.diagnostic.raw[1]=1234;alignment.diagnostic.offset[1]=2048;
  alignment.diagnostic.threshold=1.5f;alignment.diagnostic.end_phase=6;
  rx(0,0x53,NULL,0);frontend();assert(!counts[0xAB] && !s_reply_drops);
  assert(mc_start_electrical_alignment(CAL_ELEC_ALIGN_UD)==ERR_CALIBRATING);
  mc_stop_calibration();frontend();assert(!counts[0xAB]);
  /* Let only MC attempt delivery as the transport becomes ready. A full
   * queue can make room and accept the result in the same enqueue call. */
  available=true;mc_poll();available=false;
  assert(s_reply_count==REPLY_QUEUE_DEPTH-1 && !s_reply_drops && !counts[0xAB]);
  assert(mc_start_calibration(MC_CAL_RSLS)==ERR_NONE);
  alignment.offset_rad=9;alignment.diagnostic.threshold=99;drain();
  assert(counts[0xAB]==1 && last_len[0xAB]==62);
  const uint8_t *p=delivered[0xAB];
  assert(p[2]==255 && p[3]==15 && p[8]==0 && p[9]==0x26 && p[10]==0x25 && p[11]==0xa0);
  assert(p[14]==1 && p[15]==6 && p[19]==4 && p[36]==0xbf && p[37]==0xc0);
  assert(p[46]==4 && p[47]==0xd2 && p[52]==8 && p[53]==0 && p[56]==0x3f && p[57]==0xc0 && p[61]==1);
  uint8_t query=255;unsigned n=starts;rx(7,0xAB,&query,1);assert(starts==n && counts[0xAB]==2);
  reset();request(0xC0);fill();complete(ERR_CANCELLED);rx(0,0x53,NULL,0);
  frontend();assert(!counts[0xC0] && !s_reply_drops);
  drain();frontend();assert(counts[0xC0]==1 && delivered[0xC0][1]==ERR_CANCELLED && last_len[0xC0]==40);
  puts("PASS queue backpressure: retained result, copied diagnostic bytes, query recovery, broadcast isolation");
}
static void verification_order(void) {
  reset();request(0xB1);fill();vsample=true;complete(ERR_CANCELLED);verification.samples=1;
  rx(0,0x53,NULL,0);frontend();assert(vsample && !counts[0xB1]);
  available=true;can_fd_custom_flush_reply();available=false;frontend();
  assert(!vsample && s_reply_count==16 && !counts[0xB1]);
  drain();frontend();
  assert(counts[0xB2]==1 && counts[0xB1]==1 && order[sent-2]==0xB2 && order[sent-1]==0xB1);
  assert(delivered[0xB1][1]==ERR_CANCELLED && delivered[0xB1][2]==0x12 && delivered[0xB1][3]==0x34);
  assert(delivered[0xB2][4]==0x12 && delivered[0xB2][5]==0x34 && !s_reply_drops);
  frontend();assert(counts[0xB1]==1);
  puts("PASS verification: sample precedes terminal across full queue, session retained, cancellation once");
}
static void stop_and_routing(void) {
  const uint8_t cmds[]={0xAB,0xB1,0xC0};
  for(unsigned i=0;i<3;++i) {
    reset();request(cmds[i]);
    if(cmds[i]==0xC0) {uint8_t p[]={1,0};rx(7,0xC0,p,2);}
    else {uint8_t zero=0;rx(7,0x40,&zero,1);}
    assert(!active && !counts[cmds[i]]);frontend();
    assert(counts[cmds[i]]==1 && delivered[cmds[i]][cmds[i]==0xAB?0:1]==ERR_CANCELLED);
  }
  reset();uint8_t p[]={1,1,0};
  for(unsigned i=0;i<3;++i) {rx(0,cmds[i],p,3);rx(8,cmds[i],p,3);}
  assert(!starts && !sent);rx(7,0x7E,p,2);assert(!sent);
  request(0xC0);unsigned n=counts[0xC0];uint8_t ver=1;
  rx(7,0xC1,&ver,1);assert(counts[0xC1]==1 && counts[0xC0]==n && active);
  rx(7,0xC2,&ver,1);assert(delivered[0xC2][1]==ERR_STATE);
  puts("PASS stop/query/apply routing: no completion from RX, unicast accepted, broadcast/wrong-node suppressed, no ACK loop");
}
static void direct_api(void) {
  reset();assert(mc_start_electrical_alignment(CAL_ELEC_ALIGN_UD)==ERR_NONE);
  assert(mc_start_electrical_verification()==ERR_CALIBRATING);
  mc_stop_calibration();frontend();assert(!sent&&!active&&!armed);
  assert(mc_start_calibration(MC_CAL_RSLS)==ERR_NONE);complete(ERR_NONE);frontend();assert(!sent);
  assert(mc_start_electrical_verification()==ERR_NONE);mc_stop_calibration();frontend();assert(!sent);
  puts("PASS direct API/automatic-style requests: same admission/stop/release, no unsolicited CAN reply");
}
int main(void) {lifecycle();queue_and_wire();verification_order();stop_and_routing();direct_api();return 0;}
