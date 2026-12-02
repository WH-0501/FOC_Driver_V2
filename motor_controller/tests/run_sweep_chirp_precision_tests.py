"""Native chirp precision regression; no hardware access (MSVC)."""
from pathlib import Path
import argparse
import subprocess
p = argparse.ArgumentParser()
p.add_argument('--build-dir', type=Path, required=True)
a = p.parse_args()
work = a.build_dir.resolve()
work.mkdir(parents=True, exist_ok=True)
test = Path(__file__).with_name('test_sweep_chirp_precision.c').resolve()
exe = work/'chirp_precision.exe'
vcvars = Path('C:/Program Files (x86)/Microsoft Visual Studio/2022/BuildTools/VC/Auxiliary/Build/vcvars64.bat')
cmd = ['cl','/nologo','/TC','/std:c11','/utf-8','/O2','/W3','/WX',str(test),'/Fe:'+str(exe)]
batch = work/'build.cmd'
batch.write_text('@echo off\ncall "'+str(vcvars)+'" >nul\n'+subprocess.list2cmdline(cmd)+'\nexit /b %errorlevel%\n', encoding='utf-8')
subprocess.run(['cmd','/d','/c',str(batch)], cwd=work, check=True)
subprocess.run([str(exe)], cwd=work, check=True)
