"""Exercise APIs and tag-centre handoff with a temporary zero-offset fixture; never activate hardware."""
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
classes=['RobotApiBehaviorTest','HiveFallbackBehaviorTest','TestFailureDiagnosticsTest','DoorServoBehaviorTest']
results=[]
with tempfile.TemporaryDirectory(prefix='ftc-robot-api-',dir=SCRATCH) as work:
    # Handoff tests expect tag centres. Never reset the user's production offsets.
    text=(PACKAGE/'Subcode.java').read_text(encoding='utf-8-sig')
    for axis in 'XYZ':
        text,count=re.subn(rf'(private\s+static\s+final\s+double\s+AIM_OFFSET_{axis}_CM\s*=\s*)[^;]+;',r'\g<1>0;',text)
        assert count==1,(axis,count)
    configured=Path(work)/'Subcode.java'
    configured.write_text(text,encoding='utf-8')
    sources=[*(HERE/'fixtures').rglob('*.java'),configured,PACKAGE/'Shooter.java',PACKAGE/'test.java',*[HERE/(c+'.java') for c in classes]]
    built=subprocess.run([str(JDK/'javac.exe'),'-encoding','UTF-8','-d',work,*map(str,sources)],capture_output=True,text=True,encoding='utf-8',errors='replace')
    assert built.returncode==0,built.stdout+built.stderr
    for c in classes:
        ran=subprocess.run([str(JDK/'java.exe'),'-ea','-cp',work,c],capture_output=True,text=True,encoding='utf-8',errors='replace',timeout=45)
        parsed=[]
        for line in ran.stdout.splitlines():
            if line.startswith(('PASS\t','FAIL\t')):
                state,name,*error=line.split('\t',2)
                parsed.append({'name':c+'/'+name,'ok':state=='PASS',**({'error':error[0]} if error else {})})
        declared=[int(line.split('\t')[1]) for line in ran.stdout.splitlines() if line.startswith('CASES\t')]
        results.extend(parsed)
        if declared!=[len(parsed)] or (ran.returncode and not any(not r['ok'] for r in parsed)):
            results.append({'name':c+'/process-and-count','ok':False,'error':ran.stdout+ran.stderr})
assert len({r['name'] for r in results})==len(results)
report={'total':len(results),'passed':sum(r['ok'] for r in results),'failed':sum(not r['ok'] for r in results),'results':results}
(HERE/'robot_api_results.json').write_text(json.dumps(report,ensure_ascii=False,indent=2),encoding='utf-8')
for r in results:print(('PASS ' if r['ok'] else 'FAIL ')+r['name']+(': '+r['error'] if 'error' in r else ''))
print({k:report[k] for k in ('total','passed','failed')})
raise SystemExit(bool(report['failed']))
