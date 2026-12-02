"""Real alignment and FSM with a synthetic rotor and hardware boundary mocks."""
from pathlib import Path
import argparse,os,re,subprocess
p=argparse.ArgumentParser();p.add_argument('--build-dir',type=Path,required=True);p.add_argument('--sweep-enabled',action='store_true');a=p.parse_args()
root=Path(__file__).resolve().parents[1];app=root/'project/APP';out=a.build_dir.resolve();out.mkdir(parents=True,exist_ok=True)
source=(app/'FOC/foc_calibration.c').read_text(encoding='utf-8')
(out/'alignment_impl.inc').write_text(re.sub(r'^#include.*$','',source,flags=re.M),encoding='utf-8')
fault=(app/'FOC/foc_fault.c').read_text(encoding='utf-8')
(out/'alignment_protection.inc').write_text(fault[fault.index('void motor_fault_protect('):],encoding='utf-8')
cc=Path('C:/Qt/Tools/mingw1310_64/bin/gcc.exe');env=os.environ.copy();env['PATH']=str(cc.parent)+os.pathsep+env['PATH']
includes=[out,root/'tests/sweep_support',root/'tests/c06_support',app,app/'config',app/'FOC',root/'project/Board']
cmd=[str(cc),'-std=c11','-O2','-Wall','-Wextra','-Werror','-Wno-unused-function','-DFOC_SWEEP_ENABLED='+str(int(a.sweep_enabled)),*['-I'+str(x) for x in includes],str(root/'tests/test_alignment_fsm.c'),str(app/'FOC/foc_fsm.c'),str(app/'FOC/foc_math.c'),'-lm','-o',str(out/'alignment_test.exe')]
subprocess.run(cmd,cwd=out,env=env,check=True);subprocess.run([str(out/'alignment_test.exe')],cwd=out,env=env,check=True)
