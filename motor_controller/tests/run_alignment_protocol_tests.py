"""Real CAN RX/queue/poll + calibration protocol; mock motor and transport only."""
from pathlib import Path
import argparse, os, re, subprocess
p=argparse.ArgumentParser();p.add_argument('--build-dir',type=Path,required=True);p.add_argument('--msvc',action='store_true');a=p.parse_args()
root=Path(__file__).resolve().parents[1];app=root/'project/APP';out=a.build_dir.resolve();out.mkdir(parents=True,exist_ok=True)
custom=app/'comm/protocol/custom'
src=(custom/'can_fd_custom.c').read_text(encoding='utf-8')
def function(name):
    m=re.search(r'^static (?:void|bool) '+name+r'\([^;]*?\)\s*\{',src,re.M);assert m,name
    end=src.index('{',m.start())+1;depth=1
    while depth:
        depth+=(src[end]=='{')-(src[end]=='}');end+=1
    return src[m.start():end]+'\n'
impl=''.join(function(n) for n in ('can_fd_custom_flush_reply','can_fd_custom_queue_reply','can_fd_custom_reply','reply_align','reply_sample','reply_verification','write_float','send_status','can_fd_custom_calibration_event','handle_identification','can_fd_custom_id_match','can_fd_custom_on_rx','can_fd_custom_poll'))
# Exact alignment/verification command switch cases, without unrelated services.
a0=src.index('    case CAN_FD_CMD_ALIGN_ELECTRIC_ANGLE:');b0=src.index('    case CAN_FD_CMD_MCU_TEMP_CALIB:',a0)
impl+='static void calibration_command(uint8_t cmd,const uint8_t *payload,uint8_t payload_len) {error_t result;switch(cmd) {\n'+src[a0:b0]+'}}\n'
mc=(app/'mc_interface.c').read_text(encoding='utf-8')
def mc_func(name):
    m=re.search(r'^(?:static )?(?:void|bool|error_t) '+name+r'\([^;]*?\)\s*\{',mc,re.M);assert m,name
    end=mc.index('{',m.start())+1;depth=1
    while depth:
        depth+=(mc[end]=='{')-(mc[end]=='}');end+=1
    return mc[m.start():end]+'\n'
reply_state=mc[mc.index('static bool s_auto_align_pending;'):mc.index('error_t mc_init(')]
(out/'mc_protocol_requests.inc').write_text(reply_state+''.join(mc_func(n) for n in ('mc_deliver_calibration_result','mc_poll','mc_request_calibration','mc_start_calibration','mc_start_electrical_alignment','mc_start_electrical_verification','mc_stop_calibration','mc_stop_identification','mc_alignment_result')),encoding='utf-8')
(out/'calibration_transport.inc').write_text(impl,encoding='utf-8')
includes=[out,root/'tests/sweep_support',root/'tests/c06_support',app,app/'FOC',app/'config',app/'comm',custom,root/'project/Board']
sources=[root/'tests/test_calibration_protocol.c',app/'FOC/foc_fsm.c',custom/'can_fd_custom_codec.c']
cc=Path('C:/Qt/Tools/mingw1310_64/bin/gcc.exe');env=os.environ.copy();env['PATH']=str(cc.parent)+os.pathsep+env['PATH']
if a.msvc:
    cmd=['cl','/nologo','/TC','/std:c11','/utf-8','/O2','/W3',*['/I'+str(x) for x in includes],*[str(x) for x in sources],'/Fe:'+str(out/'protocol_test.exe')]
    vcvars='C:/Program Files (x86)/Microsoft Visual Studio/2022/BuildTools/VC/Auxiliary/Build/vcvars64.bat'
    batch=out/'build.cmd';batch.write_text('call "'+vcvars+'" >nul\n'+subprocess.list2cmdline(cmd)+'\nexit /b %errorlevel%')
    subprocess.run(['cmd','/d','/c',str(batch)],cwd=out,check=True)
else:
    subprocess.run([str(cc),'-std=c11','-O2','-Wall','-Wextra','-Werror','-Wno-unused-function',*['-I'+str(x) for x in includes],*[str(x) for x in sources],'-o',str(out/'protocol_test.exe')],env=env,check=True)
subprocess.run([str(out/'protocol_test.exe')],env=env,check=True)
