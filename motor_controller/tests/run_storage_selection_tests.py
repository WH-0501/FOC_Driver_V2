"""Exercise all supported default storage modes using the actual main adapter."""
from pathlib import Path
import argparse,os,subprocess
p=argparse.ArgumentParser();p.add_argument('--build-dir',type=Path,required=True);a=p.parse_args()
r=Path(__file__).resolve().parents[1];out=a.build_dir.resolve();out.mkdir(parents=True,exist_ok=True)
s=(r/'project/src/main.c').read_text(encoding='utf-8');start=s.index('motor_cfg_storage_adapter_t motor_cfg_adapter =');end=s.index('};',start)+2
(out/'storage_adapter.inc').write_text(s[start:end],encoding='utf-8')
app=r/'project/APP';incs=[out,r/'tests/sweep_support',r/'tests/c06_support',app,app/'config',app/'FOC']
cc=Path('C:/Qt/Tools/mingw1310_64/bin/gcc.exe');env=os.environ.copy();env['PATH']=str(cc.parent)+os.pathsep+env['PATH']
for mode in range(3):
 exe=out/f'storage_selection_{mode}.exe'
 cmd=[str(cc),'-std=c11','-O2','-Wall','-Wextra','-Werror','-DMOTOR_CFG_STORAGE_MODE_DEFAULT='+str(mode),*['-I'+str(x) for x in incs],str(r/'tests/test_storage_selection.c'),str(app/'config/motor_config_storage_ops.c'),'-o',str(exe)]
 subprocess.run(cmd,cwd=out,env=env,check=True);subprocess.run([str(exe)],cwd=out,env=env,check=True)
