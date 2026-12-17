"""Verify actual test button states at hardware boundaries, without a robot."""
from pathlib import Path
import json
import subprocess
import tempfile
from pedro_host_support import configure

configure()


HERE=Path(__file__).resolve().parent
PACKAGE=HERE.parents[1]/'TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmodes'
JDK=Path('E:/Androidstuidio/jbr/bin')
SCRATCH=Path('C:/Users/lenovo/AppData/Local/hermes/cache/scratch')
with tempfile.TemporaryDirectory(prefix='ftc-test-controls-',dir=SCRATCH) as work:
    sources=[*(HERE/'fixtures').rglob('*.java'),PACKAGE/'Subcode.java',PACKAGE/'Shooter.java',PACKAGE/'test.java',HERE/'TestMechanismControlsTest.java']
    built=subprocess.run([str(JDK/'javac.exe'),'-encoding','UTF-8','-d',work,*map(str,sources)],capture_output=True,text=True,encoding='utf-8',errors='replace')
    assert built.returncode==0,built.stdout+built.stderr
    ran=subprocess.run([str(JDK/'java.exe'),'-ea','-cp',work,'TestMechanismControlsTest'],capture_output=True,text=True,encoding='utf-8',errors='replace',timeout=45)
results=[]
for line in ran.stdout.splitlines():
    if line.startswith(('PASS\t','FAIL\t')):
        state,name,*error=line.split('\t',2)
        results.append({'name':name,'ok':state=='PASS',**({'error':error[0]} if error else {})})
declared=[int(line.split('\t')[1]) for line in ran.stdout.splitlines() if line.startswith('CASES\t')]
assert declared==[len(results)] and len({r['name']for r in results})==len(results),ran.stdout+ran.stderr
report={'total':len(results),'passed':sum(r['ok']for r in results),'failed':sum(not r['ok']for r in results),'results':results}
(HERE/'test_mechanism_results.json').write_text(json.dumps(report,ensure_ascii=False,indent=2),encoding='utf-8')
print(ran.stdout)
print({k:report[k]for k in ('total','passed','failed')})
raise SystemExit(bool(report['failed']or ran.returncode))
