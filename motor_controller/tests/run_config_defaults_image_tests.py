"""Compare immutable defaults to the former per-field initialization."""
from pathlib import Path
import argparse,os,subprocess
p=argparse.ArgumentParser();p.add_argument('--build-dir',type=Path,required=True);a=p.parse_args()
r=Path(__file__).resolve().parents[1];out=a.build_dir.resolve();out.mkdir(parents=True,exist_ok=True)
app=r/'project/APP';incs=[r/'tests/sweep_support',r/'tests/c06_support',app,app/'config',app/'FOC']
cc=Path('C:/Qt/Tools/mingw1310_64/bin/gcc.exe');env=os.environ.copy();env['PATH']=str(cc.parent)+os.pathsep+env['PATH']
exe=out/'defaults_image.exe'
cmd=[str(cc),'-std=c11','-O2','-Wall','-Wextra','-Werror',*['-I'+str(x) for x in incs],str(r/'tests/test_config_defaults_image.c'),str(app/'config/motor_config.c'),'-o',str(exe)]
subprocess.run(cmd,cwd=out,env=env,check=True);subprocess.run([str(exe)],cwd=out,env=env,check=True)
