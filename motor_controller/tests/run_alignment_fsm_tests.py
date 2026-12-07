"""Real alignment and FSM with a synthetic rotor and hardware boundary mocks."""
from pathlib import Path
import argparse,os,re,subprocess
p=argparse.ArgumentParser();p.add_argument('--build-dir',type=Path,required=True);p.add_argument('--sweep-enabled',action='store_true');p.add_argument('--msvc',action='store_true');a=p.parse_args()
root=Path(__file__).resolve().parents[1];app=root/'project/APP';out=a.build_dir.resolve();out.mkdir(parents=True,exist_ok=True)
source=(app/'FOC/foc_calibration.c').read_text(encoding='utf-8')
(out/'alignment_impl.inc').write_text(re.sub(r'^#include.*$','',source,flags=re.M),encoding='utf-8')
fault=(app/'FOC/foc_fault.c').read_text(encoding='utf-8')
(out/'alignment_protection.inc').write_text(fault[fault.index('void motor_fault_protect('):],encoding='utf-8')
api=(app/'mc_interface.c').read_text(encoding='utf-8')
def extract(name):
    match=re.search(r'^(?:static )?(?:error_t|void|bool) '+name+r'\([^;]*?\)\s*\{',api,re.M);assert match,name
    end=api.index('{',match.start())+1;depth=1
    while depth:
        depth+=(api[end]=='{')-(api[end]=='}');end+=1
    return api[match.start():end]+'\n'
reply_state=api[api.index('static bool s_auto_align_pending;'):api.index('error_t mc_init(')]
(out/'mc_requests.inc').write_text(reply_state+''.join(extract(n) for n in ('mc_deliver_calibration_result','mc_poll','mc_request_calibration','mc_start_calibration','mc_start_electrical_alignment','mc_start_electrical_verification','mc_stop_identification','mc_alignment_result')),encoding='utf-8')
cc=Path('C:/Qt/Tools/mingw1310_64/bin/gcc.exe');env=os.environ.copy();env['PATH']=str(cc.parent)+os.pathsep+env['PATH']
includes=[out,root/'tests/sweep_support',root/'tests/c06_support',app,app/'config',app/'FOC',root/'project/Board']
cmd=[str(cc),'-std=c11','-O2','-Wall','-Wextra','-Werror','-Wno-unused-function','-DFOC_SWEEP_ENABLED='+str(int(a.sweep_enabled)),*['-I'+str(x) for x in includes],str(root/'tests/test_alignment_fsm.c'),str(app/'FOC/foc_fsm.c'),str(app/'FOC/foc_math.c'),'-lm','-o',str(out/'alignment_test.exe')]
if a.msvc:
    options=[('/D'+x[2:] if x.startswith('-D') else '/I'+x[2:]) for x in cmd if x.startswith(('-D','-I'))]
    native=['cl','/nologo','/TC','/std:c11','/utf-8','/O2','/W3',*options,*[x for x in cmd if x.endswith('.c')],'/Fe:'+str(out/'alignment_test.exe')]
    vcvars='C:/Program Files (x86)/Microsoft Visual Studio/2022/BuildTools/VC/Auxiliary/Build/vcvars64.bat'
    batch=out/'build.cmd';batch.write_text('@echo off\ncall "'+vcvars+'" >nul\n'+subprocess.list2cmdline(native)+'\nexit /b %errorlevel%\n')
    subprocess.run(['cmd','/d','/c',str(batch)],cwd=out,check=True)
else: subprocess.run(cmd,cwd=out,env=env,check=True)
subprocess.run([str(out/'alignment_test.exe')],cwd=out,env=env,check=True)
