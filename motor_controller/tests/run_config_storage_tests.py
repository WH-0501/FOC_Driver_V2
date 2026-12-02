from pathlib import Path
import argparse,os,subprocess
p=argparse.ArgumentParser();p.add_argument('--build-dir',type=Path,required=True);p.add_argument('--msvc',action='store_true');a=p.parse_args()
r=Path(__file__).resolve().parents[1];out=a.build_dir.resolve();out.mkdir(parents=True,exist_ok=True)
cc=Path('C:/Qt/Tools/mingw1310_64/bin/gcc.exe');env=os.environ.copy();env['PATH']=str(cc.parent)+os.pathsep+env['PATH']
app=r/'project/APP';incs=[r/'tests/sweep_support',r/'tests/c06_support',app,app/'config',app/'FOC']
exe=out/'storage_test.exe'
cmd=[str(cc),'-std=c11','-O2','-Wall','-Wextra','-Werror',*['-I'+str(i) for i in incs],str(r/'tests/test_config_storage.c'),str(app/'config/motor_config.c'),str(app/'config/motor_config_storage_ops.c'),'-o',str(exe)]
if a.msvc:
    cmd=['cl','/nologo','/TC','/std:c11','/utf-8','/O2','/W3',*['/I'+str(i) for i in incs],str(r/'tests/test_config_storage.c'),str(app/'config/motor_config.c'),str(app/'config/motor_config_storage_ops.c'),'/Fe:'+str(exe)]
    vcvars='C:/Program Files (x86)/Microsoft Visual Studio/2022/BuildTools/VC/Auxiliary/Build/vcvars64.bat'
    batch=out/'build.cmd';batch.write_text('call "'+vcvars+'" >nul\n'+subprocess.list2cmdline(cmd)+'\nexit /b %errorlevel%')
    subprocess.run(['cmd','/d','/c',str(batch)],cwd=out,check=True)
else:
    subprocess.run(cmd,env=env,check=True)
subprocess.run([str(exe)],env=env,check=True)
