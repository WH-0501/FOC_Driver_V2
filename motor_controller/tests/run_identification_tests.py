"""Compile real identification code; synthetic plant only, never accesses hardware."""
from pathlib import Path
import argparse, os, subprocess
p=argparse.ArgumentParser()
p.add_argument('--build-dir',type=Path,required=True)
p.add_argument('--sweep-enabled',action='store_true',help='Prove calibration still works with the sweep dispatch build')
p.add_argument('--cc',default='C:/Qt/Tools/mingw1310_64/bin/gcc.exe')
a=p.parse_args()
root=Path(__file__).resolve().parents[1]
app=root/'project/APP'
ident=app/'FOC/identification'
out=a.build_dir.resolve(); out.mkdir(parents=True,exist_ok=True)
env=os.environ.copy(); env['PATH']=str(Path(a.cc).parent)+os.pathsep+env['PATH']
exe=out/'ident_engine_test.exe'
cmd=[a.cc,'-DFOC_SWEEP_ENABLED='+str(int(a.sweep_enabled)),'-std=c11','-O2','-Wall','-Wextra','-Werror','-I'+str(ident),'-I'+str(app/'FOC'),'-I'+str(app),
     str(root/'tests/test_ident_engine.c'),str(ident/'ident_engine.c'),str(app/'FOC/foc_math.c'),'-lm','-o',str(exe)]
subprocess.run(cmd,cwd=out,env=env,check=True)
subprocess.run([str(exe)],cwd=out,env=env,check=True)
exe=out/'ident_integration_test.exe'
# Exercise the real MC calibration entry points without linking unrelated
# sensor/storage services from the rest of mc_interface.c.
api=(app/'mc_interface.c').read_text(encoding='utf-8')
def extract(name):
    import re
    match=re.search(r'^(?:error_t|void) '+name+r'\([^;]*?\)\s*\{',api,re.M)
    assert match,name
    end=api.index('{',match.start())+1;depth=1
    while depth:
        if api[end]=='{':depth+=1
        elif api[end]=='}':depth-=1
        end+=1
    return api[match.start():end]+'\n'
(out/'ident_commands.inc').write_text(''.join(extract(n) for n in ('mc_start_calibration','mc_stop_calibration')),encoding='utf-8')
api=(app/'motor.c').read_text(encoding='utf-8')
(out/'ident_disarm.inc').write_text(''.join(extract(n) for n in ('motor_disarm','motor_shutdown')),encoding='utf-8')
includes=[out,root/'tests/sweep_support',root/'tests/c06_support',app,app/'config',app/'FOC',root/'project/Board']
cmd=[a.cc,'-DFOC_SWEEP_ENABLED='+str(int(a.sweep_enabled)),'-std=c11','-O2','-Wall','-Wextra','-Werror','-Wno-unused-function',*['-I'+str(x) for x in includes],
     str(root/'tests/test_ident_integration.c'),str(ident/'ident_engine.c'),str(app/'FOC/foc_math.c'),
     str(ident/'foc_identification.c'),str(ident/'ident_protocol.c'),str(app/'FOC/foc_fsm.c'),
     '-lm','-o',str(exe)]
subprocess.run(cmd,cwd=out,env=env,check=True)
subprocess.run([str(exe)],cwd=out,env=env,check=True)
