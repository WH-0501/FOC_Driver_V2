"""Execute the real deferred alignment reply/queue and command branch."""
from pathlib import Path
import argparse,os,re,subprocess
p=argparse.ArgumentParser();p.add_argument('--build-dir',type=Path,required=True);p.add_argument('--msvc',action='store_true');a=p.parse_args()
root=Path(__file__).resolve().parents[1];app=root/'project/APP';out=a.build_dir.resolve();out.mkdir(parents=True,exist_ok=True)
src=(app/'comm/protocol/custom/can_fd_custom.c').read_text(encoding='utf-8')
def function(name):
 m=re.search(r'^static (?:void|int32_t|int16_t) '+name+r'\([^;]*?\)\s*\{',src,re.M);assert m,name
 end=src.index('{',m.start())+1;depth=1
 while depth:
  if src[end]=='{':depth+=1
  elif src[end]=='}':depth-=1
  end+=1
 return src[m.start():end]+'\n'
stub=r'''
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "foc_calibration.h"
#define COMM_FRAME_MAX_LEN 64
#define REPLY_QUEUE_DEPTH 16
#define CAN_FD_ALIGN_REPLY_LEN 14
#define CAN_FD_ALIGN_ANGLE_SCALE 1000000.0f
#define CAN_FD_CMD_ALIGN_ELECTRIC_ANGLE 0xAB
#define CAN_FD_CMD_VERIFY_ELECTRICAL 0xB1
#define CAN_FD_CMD_VERIFY_SAMPLE 0xB2
static bool s_request_unicast=true,s_align_pending,s_verify_pending,available,done,active;
static uint16_t s_node_id=7,s_verify_session;
static motor_handle_t *s_motor;
static bool ident_ready;
static unsigned ident_polls, ident_finals;
static void ident_protocol_poll(motor_handle_t *m, void (*reply)(uint8_t,const uint8_t *,uint8_t)) {
 (void)m;ident_polls++;
 if(ident_ready){uint8_t p[28]={1,26,9};reply(0xc0,p,28);ident_ready=false;}
}
static bool vpending,vsample;
static unsigned vstarts,vfinals,vsamples;
static uint8_t vdelivered[12];
static cal_verify_result_t vresult;
static uint8_t s_reply_head,s_reply_tail,s_reply_count;
static unsigned s_reply_drops,starts,finals;
static struct { uint16_t id;uint8_t cmd,len,data[62]; } s_replies[16];
static cal_alignment_result_t terminal;
static error_t admission;
static uint8_t delivered[14];
static bool can_fd_custom_send_frame(uint32_t id,uint8_t cmd,const uint8_t *p,uint8_t n) {
 if(!available)return false;
 assert(id==7);
 if(cmd==0xc0){assert(n==28 && p[1]==26 && p[2]==9);ident_finals++;}
 if(cmd==0xAB) {assert(n==14);memcpy(delivered,p,n);finals++;}
 if(cmd==0xB1) {assert(n==12);memcpy(vdelivered,p,n);vfinals++;}
 if(cmd==0xB2) {assert(n==32);assert(p[4]==0x12 && p[5]==0x34);vsamples++;}
 return true;
}
bool cal_alignment_result(cal_alignment_result_t *r) {if(done)*r=terminal;return done;}
bool cal_alignment_active(const motor_handle_t *m) {(void)m;return active;}
error_t mc_start_electrical_alignment(cal_elec_align_method_t method) {
 starts++;if(method>4)return ERR_PARAM;
 if(admission)return admission;
 active=true;done=false;return ERR_NONE;
}
bool cal_verification_sample(cal_verify_sample_t *s) {if(!vsample)return false;memset(s,0,sizeof(*s));vsample=false;return true;}
bool cal_verification_result(cal_verify_result_t *r) {if(!vpending || active || vsample)return false;*r=vresult;return true;}
error_t mc_start_electrical_verification(void) {vstarts++;active=true;vpending=false;return ERR_NONE;}
static uint16_t can_fd_codec_read_u16_be(const uint8_t *p) {return (uint16_t)((p[0]<<8)|p[1]);}
static void can_fd_codec_write_u16_be(uint8_t *p,uint16_t v) {p[0]=v>>8;p[1]=v;}
static void can_fd_codec_write_i16_be(uint8_t *p,int16_t v) {p[0]=(uint16_t)v>>8;p[1]=(uint8_t)v;}
'''
impl=''.join(function(n) for n in ('can_fd_custom_flush_reply','can_fd_custom_reply','can_fd_rad_to_urad','can_fd_amp_to_ma','can_fd_write_i32_be','can_fd_custom_reply_align','can_fd_identification_poll','can_fd_alignment_poll','can_fd_verify_sample','can_fd_verify_result','can_fd_verification_poll'))
a0=src.index('    case CAN_FD_CMD_ALIGN_ELECTRIC_ANGLE:');b=src.index('    case CAN_FD_CMD_MCU_TEMP_CALIB:',a0)
impl+='static void command(const uint8_t *payload,uint8_t payload_len) {motor_handle_t *m=NULL; switch(0xAB) {\n'+src[a0:b]+'} }\n'
a1=src.index('    case CAN_FD_CMD_VERIFY_ELECTRICAL:');b1=src.index('    case CAN_FD_CMD_ALIGN_ELECTRIC_ANGLE:',a1)
impl+='static void verify_command(const uint8_t *payload,uint8_t payload_len) {error_t result; switch(0xB1) {\n'+src[a1:b1]+'} }\n'
tests=r'''
int main(void) {
 uint8_t method=0,dummy=1,query=255;
 command(&method,1);assert(starts==1 && s_align_pending && !finals);
 can_fd_alignment_poll();assert(!finals); /* accepted is not successful */
 for(unsigned i=0;i<16;i++)can_fd_custom_reply(1,&dummy,1);
 assert(s_reply_count==16 && !s_reply_drops);
 terminal.error=ERR_NONE;terminal.method=0;terminal.flags=15;terminal.direction=-1;
 terminal.theta_rad=1.25f;terminal.offset_rad=2.5f;terminal.probe_a=-.4f;done=true;active=false;
 s_request_unicast=false; /* unrelated broadcasts after the request */
 can_fd_alignment_poll();assert(s_align_pending && !s_reply_drops);
 available=true;can_fd_custom_flush_reply();can_fd_alignment_poll();
 assert(!s_align_pending && !s_request_unicast && !s_reply_drops);
 terminal.offset_rad=9; /* queued reply must be an immutable copy */
 while(s_reply_count)can_fd_custom_flush_reply();
 assert(finals==1 && delivered[0]==0 && delivered[2]==255 && delivered[3]==15);
 assert(delivered[8]==0 && delivered[9]==0x26 && delivered[10]==0x25 && delivered[11]==0xA0);
 for(unsigned i=0;i<5;i++)can_fd_alignment_poll();
 assert(finals==1);
 s_request_unicast=true;command(&query,1);assert(finals==2 && starts==1);
 command(&method,1);assert(starts==2 && s_align_pending);
 command(&method,1);assert(starts==2 && delivered[0]==ERR_CALIBRATING);
 terminal.error=ERR_CANCELLED;terminal.flags=0;done=true;active=false;
 can_fd_alignment_poll();assert(delivered[0]==ERR_CANCELLED && !s_align_pending);
 admission=ERR_FAULT_LATCHED;command(&method,1);
 assert(delivered[0]==ERR_FAULT_LATCHED && !s_align_pending && delivered[3]==0);
 unsigned n=finals;done=false;active=true;command(&query,1);assert(finals==n);
 active=false;command(&query,1);assert(delivered[0]==ERR_STATE);
 uint8_t request[3]={1,0x12,0x34};active=false;s_request_unicast=true;
 verify_command(request,3);assert(vstarts==1 && s_verify_pending && !vfinals);
 verify_command(request,3);assert(vstarts==1 && vdelivered[1]==ERR_CALIBRATING);
 unsigned nf=vfinals;command(&method,1);assert(delivered[0]==ERR_CALIBRATING);
 available=false;for(unsigned i=0;i<16;i++)can_fd_custom_reply(1,&dummy,1);
 vpending=true;active=false;vsample=true;vresult.error=ERR_CANCELLED;vresult.samples=1;
 s_request_unicast=false;can_fd_verification_poll();assert(vsample && s_verify_pending);
 available=true;can_fd_custom_flush_reply();available=false;can_fd_verification_poll();
 assert(!vsample && s_verify_pending); /* Last sample fills queue, terminal waits. */
 available=true;while(s_reply_count) {can_fd_custom_flush_reply();}
 can_fd_verification_poll();
 assert(vsamples==1 && vfinals==nf+1 && !s_verify_pending && !s_request_unicast);
 assert(vdelivered[1]==ERR_CANCELLED && vdelivered[2]==0x12 && vdelivered[3]==0x34 && vdelivered[5]==1);
 can_fd_verification_poll();assert(vfinals==nf+1);
 s_request_unicast=true;verify_command(request,2);assert(vdelivered[1]==ERR_PARAM && vstarts==1);
 /* Same real reply ring for identification: full queue cannot consume a result. */
 s_request_unicast=true;available=false;
 for(unsigned i=0;i<16;i++)can_fd_custom_reply(1,&dummy,1);
 ident_ready=true;s_request_unicast=false;unsigned polls=ident_polls;
 can_fd_identification_poll();assert(ident_ready && ident_polls==polls && !ident_finals);
 available=true;can_fd_custom_flush_reply();available=false;
 can_fd_identification_poll();assert(!ident_ready && !s_request_unicast && !ident_finals && !s_reply_drops);
 available=true;while(s_reply_count)can_fd_custom_flush_reply();
 assert(ident_finals==1);can_fd_identification_poll();assert(ident_finals==1);
 puts("PASS deferred C0: reserved queue slot, retained result, broadcast isolation and exactly one delivery");
 puts("PASS deferred verification: start-only ACK, duplicate/cross-job rejection, queued samples before terminal, queue backpressure, cancellation, session identity and broadcast isolation");
 puts("PASS deferred 0xAB: terminal-only, full TX queue retry, broadcast isolation, immutable payload, once-only automatic reply, duplicate start, cancellation, rejection, read-only recovery");return 0;
}
'''
(out/'test.c').write_text(stub+impl+tests,encoding='utf-8')
cc=Path('C:/Qt/Tools/mingw1310_64/bin/gcc.exe');env=os.environ.copy();env['PATH']=str(cc.parent)+os.pathsep+env['PATH']
includes=[root/'tests/sweep_support',root/'tests/c06_support',app,app/'FOC',app/'config']
if a.msvc:
    cmd=['cl','/nologo','/TC','/std:c11','/utf-8','/O2','/W3',*['/I'+str(x) for x in includes],str(out/'test.c'),'/Fe:'+str(out/'protocol_test.exe')]
    vcvars='C:/Program Files (x86)/Microsoft Visual Studio/2022/BuildTools/VC/Auxiliary/Build/vcvars64.bat'
    batch=out/'build.cmd';batch.write_text('call "'+vcvars+'" >nul\n'+subprocess.list2cmdline(cmd)+'\nexit /b %errorlevel%')
    subprocess.run(['cmd','/d','/c',str(batch)],cwd=out,check=True)
else:
    subprocess.run([str(cc),'-std=c11','-O2','-Wall','-Wextra','-Werror','-Wno-unused-function',*['-I'+str(x) for x in includes],str(out/'test.c'),'-o',str(out/'protocol_test.exe')],env=env,check=True)
subprocess.run([str(out/'protocol_test.exe')],env=env,check=True)
