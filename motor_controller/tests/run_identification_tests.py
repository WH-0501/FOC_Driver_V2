"""Compile real identification code; synthetic plant only, never accesses hardware."""
from pathlib import Path
import argparse, os, subprocess
p=argparse.ArgumentParser()
p.add_argument('--build-dir',type=Path,required=True)
p.add_argument('--sweep-enabled',action='store_true',help='Prove calibration still works with the sweep dispatch build')
p.add_argument('--cc',default='C:/Qt/Tools/mingw1310_64/bin/gcc.exe')
p.add_argument('--msvc',action='store_true',help='Build native Windows tests with MSVC instead of GCC')
a=p.parse_args()
root=Path(__file__).resolve().parents[1]
app=root/'project/APP'
ident=app/'FOC/identification'
out=a.build_dir.resolve(); out.mkdir(parents=True,exist_ok=True)
env=os.environ.copy(); env['PATH']=str(Path(a.cc).parent)+os.pathsep+env['PATH']
def compile_test(cmd):
    if not a.msvc:
        subprocess.run(cmd,cwd=out,env=env,check=True); return
    options=[('/D'+x[2:] if x.startswith('-D') else '/I'+x[2:]) for x in cmd if x.startswith(('-D','-I'))]
    sources=[x for x in cmd if x.endswith('.c')]
    native=['cl','/nologo','/TC','/std:c11','/utf-8','/O2','/W3',*options,*sources,'/Fe:'+str(exe)]
    vcvars=Path('C:/Program Files (x86)/Microsoft Visual Studio/2022/BuildTools/VC/Auxiliary/Build/vcvars64.bat')
    batch=out/'compile.cmd'
    batch.write_text('@echo off\ncall "'+str(vcvars)+'" >nul\n'+subprocess.list2cmdline(native)+'\nexit /b %errorlevel%\n')
    subprocess.run(['cmd','/d','/c',str(batch)],cwd=out,check=True)

exe=out/'ident_engine_test.exe'
cmd=[a.cc,'-DFOC_SWEEP_ENABLED='+str(int(a.sweep_enabled)),'-std=c11','-O2','-Wall','-Wextra','-Werror','-I'+str(ident),'-I'+str(app/'FOC'),'-I'+str(app),
     str(root/'tests/test_ident_engine.c'),str(ident/'ident_engine.c'),str(app/'FOC/foc_math.c'),'-lm','-o',str(exe)]
compile_test(cmd)
subprocess.run([str(exe)],cwd=out,env=env,check=True)
exe=out/'ident_stages_test.exe'
cmd=[a.cc,'-std=c11','-O2','-Wall','-Wextra','-Werror','-I'+str(ident),'-I'+str(app/'FOC'),'-I'+str(app),str(root/'tests/test_ident_stages.c'),str(ident/'ident_engine.c'),str(app/'FOC/foc_math.c'),'-lm','-o',str(exe)]
compile_test(cmd)
subprocess.run([str(exe)],cwd=out,env=env,check=True)
exe=out/'ident_integration_test.exe'
# Exercise the real MC calibration entry points without linking unrelated
# sensor/storage services from the rest of mc_interface.c.
api=(app/'mc_interface.c').read_text(encoding='utf-8')
def extract(name):
    import re
    match=re.search(r'^(?:static )?(?:error_t|void|bool) '+name+r'\([^;]*?\)\s*\{',api,re.M)
    assert match,name
    end=api.index('{',match.start())+1;depth=1
    while depth:
        if api[end]=='{':depth+=1
        elif api[end]=='}':depth-=1
        end+=1
    return api[match.start():end]+'\n'
reply_state=api[api.index('static bool s_auto_align_pending;'):api.index('error_t mc_init(')]
(out/'ident_commands.inc').write_text(reply_state+''.join(extract(n) for n in ('mc_deliver_calibration_result','mc_poll','mc_request_calibration','mc_start_calibration','mc_stop_calibration','mc_start_electrical_alignment','mc_start_electrical_verification','mc_stop_identification','mc_alignment_result')),encoding='utf-8')
api=(app/'comm/protocol/custom/can_fd_custom.c').read_text(encoding='utf-8')
# Extract static functions too; the numerical fixture uses the actual decoder
# and MC event encoder with a small in-memory reply sink.
api=api.replace('static void ','void ').replace('static bool ','bool ')
(out/'ident_wire.inc').write_text(''.join(extract(n) for n in ('reply_align','reply_sample','reply_verification','write_float','send_status','can_fd_custom_calibration_event','handle_identification')),encoding='utf-8')
api=(app/'motor.c').read_text(encoding='utf-8')
(out/'ident_disarm.inc').write_text(''.join(extract(n) for n in ('motor_disarm','motor_shutdown')),encoding='utf-8')
includes=[out,root/'tests/sweep_support',root/'tests/c06_support',app,app/'config',app/'FOC',app/'comm',root/'project/Board']
cmd=[a.cc,'-DFOC_SWEEP_ENABLED='+str(int(a.sweep_enabled)),'-std=c11','-O2','-Wall','-Wextra','-Werror','-Wno-unused-function',*['-I'+str(x) for x in includes],
     str(root/'tests/test_ident_integration.c'),str(ident/'ident_engine.c'),str(app/'FOC/foc_math.c'),
     str(ident/'foc_identification.c'),str(app/'comm/protocol/custom/can_fd_custom_codec.c'),str(app/'FOC/foc_fsm.c'),
     '-lm','-o',str(exe)]
compile_test(cmd)
subprocess.run([str(exe)],cwd=out,env=env,check=True)
