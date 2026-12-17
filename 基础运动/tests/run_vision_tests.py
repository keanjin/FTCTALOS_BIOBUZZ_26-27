"""Test tag-centre behavior with a temporary zero-offset configuration; geometry has its own runner."""
from pathlib import Path
import json
import re
import subprocess
import tempfile
from pedro_host_support import configure

configure()


HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
PACKAGE = ROOT / 'TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmodes'
JDK = Path('E:/Androidstuidio/jbr/bin')
SCRATCH = Path('C:/Users/lenovo/AppData/Local/hermes/cache/scratch')
results = []
SCRATCH.mkdir(parents=True, exist_ok=True)
with tempfile.TemporaryDirectory(prefix='ftc-vision-', dir=SCRATCH) as work:
    # These scenarios aim at tag centres, not the user's live aperture calibration.
    text=(PACKAGE/'Subcode.java').read_text(encoding='utf-8-sig')
    for axis in 'XYZ':
        text,count=re.subn(rf'(private\s+static\s+final\s+double\s+AIM_OFFSET_{axis}_CM\s*=\s*)[^;]+;',r'\g<1>0;',text)
        assert count==1,(axis,count)
    configured=Path(work)/'Subcode.java'
    configured.write_text(text,encoding='utf-8')
    sources = [*(HERE/'fixtures').rglob('*.java'), configured, PACKAGE/'Shooter.java', HERE/'VisionBehaviorTest.java']
    compiled = subprocess.run([str(JDK/'javac.exe'), '-encoding', 'UTF-8', '-d', work, *map(str,sources)],
                              capture_output=True, text=True, encoding='utf-8', errors='replace')
    if compiled.returncode:
        results.append({'name':'vision/compile', 'ok':False, 'error':compiled.stdout+compiled.stderr})
    else:
        ran = subprocess.run([str(JDK/'java.exe'), '-ea', '-cp', work, 'VisionBehaviorTest'],
                             capture_output=True, text=True, encoding='utf-8', errors='replace', timeout=30)
        for line in ran.stdout.splitlines():
            if line.startswith(('PASS\t','FAIL\t')):
                state,name,*error = line.split('\t',2)
                results.append({'name':'vision/'+name,'ok':state=='PASS',**({'error':error[0]} if error else {})})
        declared = [int(line.split('\t')[1]) for line in ran.stdout.splitlines() if line.startswith('CASES\t')]
        assert declared == [len(results)], (declared,len(results),ran.stdout,ran.stderr)
        assert len({x['name'] for x in results}) == len(results)
        if ran.returncode:
            results.append({'name':'vision/java-process','ok':False,'error':ran.stdout+ran.stderr})
report = {'total':len(results),'passed':sum(r['ok'] for r in results),
          'failed':sum(not r['ok'] for r in results),'results':results}
(HERE/'vision_results.json').write_text(json.dumps(report,ensure_ascii=False,indent=2),encoding='utf-8')
for result in results:
    print(('PASS ' if result['ok'] else 'FAIL ')+result['name']+(': '+result['error'] if 'error' in result else ''))
print({key:report[key] for key in ('total','passed','failed')})
raise SystemExit(bool(report['failed']))
