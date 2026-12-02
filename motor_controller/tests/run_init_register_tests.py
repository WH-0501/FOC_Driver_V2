"""Compare compact initialization code to the original vendor bitfield code."""
from pathlib import Path
import argparse, subprocess
p=argparse.ArgumentParser();p.add_argument('--build-dir',type=Path,required=True);a=p.parse_args()
root=Path(__file__).resolve().parents[1];tests=root/'tests'
work=a.build_dir.resolve();work.mkdir(parents=True,exist_ok=True)
def function(source,name):
 start=source.index('void '+name+'(');start=source.rfind('\n',0,start)+1
 brace=source.index('{',start);end=brace+1;depth=1
 while depth:
  depth+=(source[end]=='{')-(source[end]=='}');end+=1
 return source[start:end]+'\n'
impl=''
for module,names in [('adc',('adc_sampletime_set','adc_ordinary_channel_set','adc_preempt_channel_set')),('tmr',('tmr_output_field_set','tmr_output_channel_config'))]:
 source=(root/f'libraries/drivers/src/at32m412_416_{module}.c').read_text(encoding='utf-8')
 impl+=''.join(function(source,name) for name in names)
(work/'init_impl.inc').write_text(impl,encoding='utf-8')
exe=work/'init_registers.exe'
incs=[work,tests/'init_support',root/'libraries/drivers/inc']
cmd=['cl','/nologo','/TC','/std:c11','/utf-8','/O2','/W3',*['/I'+str(x) for x in incs],str(tests/'test_init_registers.c'),'/Fe:'+str(exe)]
vcvars=Path('C:/Program Files (x86)/Microsoft Visual Studio/2022/BuildTools/VC/Auxiliary/Build/vcvars64.bat')
batch=work/'build.cmd';batch.write_text('@echo off\ncall "'+str(vcvars)+'" >nul\n'+subprocess.list2cmdline(cmd)+'\nexit /b %errorlevel%\n')
subprocess.run(['cmd','/d','/c',str(batch)],cwd=work,check=True)
subprocess.run([str(exe)],cwd=work,check=True)
