"""Compile actual protocol reply queue/on_rx functions against a fake CAN port."""
from pathlib import Path
import argparse
import re
import subprocess

p = argparse.ArgumentParser()
p.add_argument('--build-dir', type=Path, required=True)
a = p.parse_args()
root = Path(__file__).resolve().parents[1]
src = (root/'project/APP/comm/protocol/custom/can_fd_custom.c').read_text(encoding='utf-8')

def function(name):
    match = re.search(r'^static (?:void|bool) '+name+r'\([^;]*?\)\s*\{', src, re.M)
    start = match.start()
    end = src.index('{', start)+1
    depth = 1
    while depth:
        depth += (src[end] == '{') - (src[end] == '}')
        end += 1
    return src[start:end]+'\n'

code = r'''
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <assert.h>
#include <stdio.h>
#define COMM_FRAME_MAX_LEN 64u
#define CAN_FD_IAP_ID 0x7FFu
#define CAN_FD_CMD_IAP_ENTER 0xF8u
#define CAN_FD_CMD_VERIFY_ELECTRICAL 0xB1u
#define CAN_FD_CMD_GET_SPEED_LIMITS 0xB5u
#define CAN_FD_CMD_SET_CURRENT_SOFT_SPEED 0xB6u
#define CAN_FD_CMD_COMMAND_ACK 0x7Eu
#define CAN_FD_CMD_ALIGN_ELECTRIC_ANGLE 0xABu
#define IDENT_CMD_CONTROL 0xC0u
#define IDENT_CMD_APPLY 0xC2u
#define SWEEP_CMD_CONTROL 0xBCu
#define SWEEP_CMD_RESULT 0xBEu
#define SWEEP_STOP 1u
static void *s_motor;
static unsigned sweep_stops;
static void foc_sweep_stop(void *m, unsigned reason) {(void)m;assert(reason==SWEEP_STOP);++sweep_stops;}
/* Alignment/identification lifecycle and terminal queues are exercised by
 * run_alignment_protocol_tests.py. This fixture isolates on_rx ACK routing. */
static bool cal_alignment_active(const void *m) {(void)m;return false;}
static int mc_disable(void) {return 0;}
static void mc_stop_calibration(void) {}
typedef struct { uint32_t id; uint8_t len; bool bulk; const uint8_t *data; } comm_frame_t;
static uint16_t s_node_id=3;
static unsigned blocked, sent, handled;
static uint8_t last_cmd,last_data[64];
static bool active;
static bool can_fd_custom_send_frame(uint32_t id,uint8_t cmd,const uint8_t *p,uint8_t n) {
  assert(id==3);if(blocked)return false;sent++;last_cmd=cmd;memcpy(last_data,p,n);return true;
}
static bool can_fd_iap_is_active(void) {return active;}
static bool can_fd_custom_id_match(uint32_t id) {return id==3||id==0||id==CAN_FD_IAP_ID;}
static void can_fd_iap_on_rx(const comm_frame_t *f) {(void)f;}
static void can_fd_custom_handle_command(uint8_t cmd,const uint8_t *p,uint8_t n) {(void)cmd;(void)p;(void)n;handled++;}
'''
start = src.index('static bool s_request_unicast;')
end = src.index('/**', start)
code += src[start:end]
code += function('can_fd_custom_flush_reply')+function('can_fd_custom_queue_reply')+function('can_fd_custom_reply')+function('can_fd_custom_on_rx')
code += r'''
int main(void) {
 uint8_t payload[3]={23,0x40,1}; comm_frame_t f={3,3,false,payload};
 blocked=1;can_fd_custom_on_rx(&f);assert(handled==1&&sent==0&&s_reply_count==1);
 payload[0]=99; /* queued payload must be copied, not a pointer to RX scratch */
 blocked=0;can_fd_custom_flush_reply();assert(sent==1&&last_cmd==0x7E&&last_data[0]==23&&last_data[1]==0x40);
 f.id=0;can_fd_custom_on_rx(&f);assert(handled==2&&sent==1);
 can_fd_custom_reply(0x40,payload,1);assert(sent==1); /* no broadcast reply storm */
 f.id=3;payload[1]=0x7E;can_fd_custom_on_rx(&f);assert(handled==2&&sent==1);
 payload[1]=0x41;active=true;can_fd_custom_on_rx(&f);assert(sent==1);active=false;
 blocked=1;s_request_unicast=true;
 for(unsigned i=0;i<REPLY_QUEUE_DEPTH+1;i++)can_fd_custom_reply(0x40,payload,1);
 assert(s_reply_count==REPLY_QUEUE_DEPTH&&s_reply_drops==1);
 blocked=0;while(s_reply_count)can_fd_custom_flush_reply();
 assert(sent==REPLY_QUEUE_DEPTH+1);
 const uint8_t unicast_only[]={0xab,0xb1,0xb5,0xb6,0xbc,0xbd,0xbe,0xc0,0xc1,0xc2};
 for(unsigned k=0;k<sizeof(unicast_only);++k) {
   unsigned cmd=unicast_only[k];
   unsigned before=handled;
   payload[1]=(uint8_t)cmd;f.id=0;can_fd_custom_on_rx(&f);assert(handled==before);
   f.id=3;can_fd_custom_on_rx(&f);assert(handled==before+1);
 }
 payload[1]=CAN_FD_CMD_IAP_ENTER;f.id=CAN_FD_IAP_ID;
 can_fd_custom_on_rx(&f);assert(sweep_stops==1);
 f.id=3;can_fd_custom_on_rx(&f);assert(sweep_stops==2);
 puts("PASS command ACK: unicast identity, broadcast suppression, busy retry, copied payload, bounded queue, no ACK loop");
 return 0;
}
'''
w = a.build_dir.resolve()
w.mkdir(parents=True, exist_ok=True)
(w/'ack_test.c').write_text(code, encoding='utf-8')
vc = Path(r'C:/Program Files (x86)/Microsoft Visual Studio/2022/BuildTools/VC/Auxiliary/Build/vcvars64.bat')
batch = w/'build.cmd'
batch.write_text(f'@echo off\ncall "{vc}" >nul\ncl /nologo /TC /std:c11 /utf-8 /W3 /WX ack_test.c /Fe:ack_test.exe\nexit /b %errorlevel%', encoding='utf-8')
subprocess.run(['cmd', '/d', '/c', str(batch)], cwd=w, check=True)
subprocess.run([str(w/'ack_test.exe')],cwd=w,check=True)
