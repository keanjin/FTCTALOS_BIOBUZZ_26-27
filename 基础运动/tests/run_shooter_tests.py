"""Run actual shooter controller Java with synthetic boundary data, never modify production calibration."""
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
results=[]
original=(PACKAGE/'Subcode.java').read_text(encoding='utf-8-sig')
for mode in ('production','unconfigured','configured','angle-changed','height-changed','pidf-changed','integral','capped','invalid-pid','invalid-power','invalid-sign'):
    text=original
    if mode!='production':
        value='Double.NaN' if mode=='unconfigured' else '1.5'
        text,count=re.subn(r'(REFERENCE_CAMERA_DISTANCE_M\s*=\s*)[^;]+;',rf'\g<1>{value};',text)
        assert count==1
    if mode in ('angle-changed','height-changed'):
        key,value=('LAUNCH_ANGLE_FROM_VERTICAL_DEG','45') if mode=='angle-changed' else ('EXIT_HEIGHT_M','.4')
        text,count=re.subn(rf'(?m)^(    static final double {key}\s*=\s*)[^;]+;',rf'\g<1>{value};',text)
        assert count==1
    settings={
        'pidf-changed':{'PID_P':'.0002','PID_I':'.00003','PID_D':'.000001','PID_F':'.0001'},
        'integral':{'PID_P':'0','PID_I':'.001','PID_F':'.00015','SHOOTER_MAX_INTEGRAL_POWER':'.5','SHOOTER_MAX_POWER':'.6'},
        'capped':{'SHOOTER_MAX_POWER':'.7'},
        'invalid-pid':{'PID_P':'Double.NaN'},
        'invalid-power':{'SHOOTER_MAX_POWER':'1.2'},
        'invalid-sign':{'SHOOTER_ENCODER_SIGN':'0'},
    }.get(mode,{})
    for key,value in settings.items():
        text,count=re.subn(rf'(static final double {key}\s*=\s*)[^;]+;',rf'\g<1>{value};',text)
        assert count==1
    with tempfile.TemporaryDirectory(prefix='ftc-shooter-',dir=SCRATCH) as work:
        work=Path(work)
        (work/'Subcode.java').write_text(text,encoding='utf-8')
        sources=[*(HERE/'fixtures').rglob('*.java'),work/'Subcode.java',PACKAGE/'Shooter.java',HERE/'ShooterBehaviorTest.java']
        built=subprocess.run([str(JDK/'javac.exe'),'-encoding','UTF-8','-d',str(work),*map(str,sources)],capture_output=True,text=True,encoding='utf-8',errors='replace')
        if built.returncode:
            raise AssertionError(built.stdout+built.stderr)
        ran=subprocess.run([str(JDK/'java.exe'),'-ea','-cp',str(work),'org.firstinspires.ftc.teamcode.opmodes.ShooterBehaviorTest',mode],capture_output=True,text=True,encoding='utf-8',errors='replace',timeout=30)
        parsed=[]
        for line in ran.stdout.splitlines():
            if line.startswith(('PASS\t','FAIL\t')):
                state,name,*error=line.split('\t',2)
                parsed.append({'name':mode+'/'+name,'ok':state=='PASS',**({'error':error[0]} if error else {})})
        declared=[int(line.split('\t')[1]) for line in ran.stdout.splitlines() if line.startswith('CASES\t')]
        results.extend(parsed)
        if ran.returncode or declared!=[len(parsed)]:
            results.append({'name':mode+'/process-and-case-count','ok':False,'error':ran.stdout+ran.stderr})
assert len({r['name'] for r in results})==len(results)
report={'total':len(results),'passed':sum(r['ok'] for r in results),'failed':sum(not r['ok'] for r in results),'results':results}
(HERE/'shooter_results.json').write_text(json.dumps(report,ensure_ascii=False,indent=2),encoding='utf-8')
for r in results: print(('PASS ' if r['ok'] else 'FAIL ')+r['name']+(': '+r['error'] if 'error' in r else ''))
print({k:report[k] for k in ('total','passed','failed')})
raise SystemExit(bool(report['failed']))
