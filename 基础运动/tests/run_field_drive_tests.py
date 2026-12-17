"""Execute real field-oriented manual drive; power variants modify temporary copies only."""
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
original=(PACKAGE/'Subcode.java').read_text(encoding='utf-8-sig')
variants=[('current',{}),('slow-translation',{'TRANSLATION_POWER':'0.25'}),('slow-turn',{'TURN_POWER':'0.12'})]
results=[]
for label,changes in variants:
    text=original
    for key,value in changes.items():
        text,n=re.subn(rf'(private static final double {key}\s*=\s*)[^;]+;',rf'\g<1>{value};',text)
        assert n==1,(key,n)
    with tempfile.TemporaryDirectory(prefix='ftc-field-drive-',dir=SCRATCH) as work:
        work=Path(work)
        (work/'Subcode.java').write_text(text,encoding='utf-8')
        sources=[*(HERE/'fixtures').rglob('*.java'),work/'Subcode.java',PACKAGE/'Shooter.java',HERE/'FieldDriveBehaviorTest.java']
        built=subprocess.run([str(JDK/'javac.exe'),'-encoding','UTF-8','-d',str(work),*map(str,sources)],capture_output=True,text=True,encoding='utf-8',errors='replace')
        assert built.returncode==0,built.stdout+built.stderr
        ran=subprocess.run([str(JDK/'java.exe'),'-ea','-cp',str(work),'FieldDriveBehaviorTest'],capture_output=True,text=True,encoding='utf-8',errors='replace',timeout=45)
        parsed=[]
        for line in ran.stdout.splitlines():
            if line.startswith(('PASS\t','FAIL\t')):
                status,name,*error=line.split('\t',2)
                parsed.append({'name':label+'/'+name,'ok':status=='PASS',**({'error':error[0]} if error else {})})
        declared=[int(line.split('\t')[1]) for line in ran.stdout.splitlines() if line.startswith('CASES\t')]
        assert declared==[len(parsed)],(ran.stdout,ran.stderr)
        assert bool(ran.returncode)==any(not r['ok'] for r in parsed),(ran.stdout,ran.stderr)
        results.extend(parsed)
assert len({r['name'] for r in results})==len(results)
report={'total':len(results),'passed':sum(r['ok'] for r in results),'failed':sum(not r['ok'] for r in results),'results':results}
(HERE/'field_drive_results.json').write_text(json.dumps(report,ensure_ascii=False,indent=2),encoding='utf-8')
for r in results:print(('PASS ' if r['ok'] else 'FAIL ')+r['name']+(': '+r['error'] if 'error' in r else ''))
print({k:report[k] for k in ('total','passed','failed')})
raise SystemExit(bool(report['failed']))
