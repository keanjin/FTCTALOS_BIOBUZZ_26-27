"""Legacy gamepad2 library compatibility; current RT/door controls have their own runner."""
from pathlib import Path
import json
import re
import subprocess
import tempfile
from pedro_host_support import configure

configure()


HERE=Path(__file__).resolve().parent
PACKAGE=HERE.parents[1]/'TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmodes'
JDK=Path('E:/Androidstuidio/jbr/bin')
SCRATCH=Path('C:/Users/lenovo/AppData/Local/hermes/cache/scratch')
source=(PACKAGE/'Subcode.java').read_text(encoding='utf-8-sig')
source,n=re.subn(r'(REFERENCE_CAMERA_DISTANCE_M\s*=\s*)[^;]+;',r'\g<1>1.5;',source)
assert n==1
with tempfile.TemporaryDirectory(prefix='ftc-shooter-integration-',dir=SCRATCH) as work:
    work=Path(work)
    (work/'Subcode.java').write_text(source,encoding='utf-8')
    sources=[*(HERE/'fixtures').rglob('*.java'),PACKAGE/'Shooter.java',work/'Subcode.java',PACKAGE/'test.java',HERE/'ShooterIntegrationTest.java']
    built=subprocess.run([str(JDK/'javac.exe'),'-encoding','UTF-8','-d',str(work),*map(str,sources)],capture_output=True,text=True,encoding='utf-8',errors='replace')
    assert built.returncode==0,built.stdout+built.stderr
    ran=subprocess.run([str(JDK/'java.exe'),'-ea','-cp',str(work),'org.firstinspires.ftc.teamcode.opmodes.ShooterIntegrationTest'],capture_output=True,text=True,encoding='utf-8',errors='replace',timeout=45)
results=[]
for line in ran.stdout.splitlines():
    if line.startswith(('PASS\t','FAIL\t')):
        state,name,*error=line.split('\t',2)
        results.append({'name':'legacy-integration/'+name,'ok':state=='PASS',**({'error':error[0]} if error else {})})
declared=[int(line.split('\t')[1]) for line in ran.stdout.splitlines() if line.startswith('CASES\t')]
assert declared==[len(results)],(ran.stdout,ran.stderr)
assert len({r['name'] for r in results})==len(results)
report={'total':len(results),'passed':sum(r['ok'] for r in results),'failed':sum(not r['ok'] for r in results),'results':results}
(HERE/'shooter_integration_results.json').write_text(json.dumps(report,ensure_ascii=False,indent=2),encoding='utf-8')
for r in results: print(('PASS ' if r['ok'] else 'FAIL ')+r['name']+(': '+r['error'] if 'error' in r else ''))
print({k:report[k] for k in ('total','passed','failed')})
if ran.returncode: print(ran.stderr)
raise SystemExit(bool(report['failed']) or ran.returncode!=0)
