from pathlib import Path
import json
import re
import subprocess
import tempfile
from pedro_host_support import configure

configure()


HERE=Path(__file__).resolve().parent
ROOT=HERE.parents[1]
PACKAGE=ROOT/'TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmodes'
JDK=Path('E:/Androidstuidio/jbr/bin')
SCRATCH=Path('C:/Users/lenovo/AppData/Local/hermes/cache/scratch')
results=[]
if not (PACKAGE/'test.java').exists():
    results.append({'name':'test/source-exists','ok':False,'error':'test.java has not been created'})
else:
    original=(PACKAGE/'test.java').read_text(encoding='utf-8-sig')
    for mode in ('unconfigured','configured','actual-start'):
        text=original
        for key in ('START_X_CM','START_Y_CM','START_HEADING_DEG'):
            if mode=='actual-start': break  # Exercise user's real constructor values, not zero-normalized fixtures.
            value='0' if mode=='configured' else 'Double.NaN'
            text,count=re.subn(rf'(private\s+static\s+final\s+double\s+{key}\s*=\s*)[^;]+;',rf'\g<1>{value};',text)
            assert count==1
        with tempfile.TemporaryDirectory(prefix='ftc-teleop-',dir=SCRATCH) as work:
            work=Path(work)
            (work/'test.java').write_text(text,encoding='utf-8')
            sources=[*(HERE/'fixtures').rglob('*.java'),PACKAGE/'Subcode.java',PACKAGE/'Shooter.java',work/'test.java',HERE/'TeleOpBehaviorTest.java',HERE/'ManualBindingActualStartTest.java']
            compiled=subprocess.run([str(JDK/'javac.exe'),'-encoding','UTF-8','-d',str(work),*map(str,sources)],capture_output=True,text=True,encoding='utf-8',errors='replace')
            if compiled.returncode:
                results.append({'name':mode+'/compile','ok':False,'error':compiled.stdout+compiled.stderr})
                continue
            classname='ManualBindingActualStartTest' if mode=='actual-start' else 'TeleOpBehaviorTest'
            ran=subprocess.run([str(JDK/'java.exe'),'-ea','-cp',str(work),classname,mode],capture_output=True,text=True,encoding='utf-8',errors='replace',timeout=20)
            parsed=[]
            for line in ran.stdout.splitlines():
                if line.startswith(('PASS\t','FAIL\t')):
                    status,name,*error=line.split('\t',2)
                    parsed.append({'name':mode+'/'+name,'ok':status=='PASS',**({'error':error[0]} if error else {})})
            declared=[int(line.split('\t')[1]) for line in ran.stdout.splitlines() if line.startswith('CASES\t')]
            assert declared==[len(parsed)],(ran.stdout,ran.stderr)
            assert ran.returncode==0,(ran.stdout,ran.stderr)
            results.extend(parsed)
assert len({r['name'] for r in results})==len(results)
report={'total':len(results),'passed':sum(r['ok'] for r in results),'failed':sum(not r['ok'] for r in results),'results':results}
(HERE/'teleop_results.json').write_text(json.dumps(report,ensure_ascii=False,indent=2),encoding='utf-8')
for r in results: print(('PASS ' if r['ok'] else 'FAIL ')+r['name']+(': '+r['error'] if 'error' in r else ''))
print({k:report[k] for k in ('total','passed','failed')})
raise SystemExit(bool(report['failed']))
