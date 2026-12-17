"""Execute actual Java geometry, range and live-state logic in temporary configurations."""
from pathlib import Path
import json
import re
import subprocess
import tempfile
from pedro_host_support import configure

configure()


HERE=Path(__file__).resolve().parent
ROOT=HERE.parents[1]
SOURCE=ROOT/'TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmodes/Subcode.java'
JDK=Path('E:/Androidstuidio/jbr/bin')
SCRATCH=Path('C:/Users/lenovo/AppData/Local/hermes/cache/scratch')
original=SOURCE.read_text(encoding='utf-8-sig')
variants=[('default',{}),
    ('x-right',{'AIM_OFFSET_X_CM':'20'}),('x-left',{'AIM_OFFSET_X_CM':'-20'}),
    ('y-up',{'AIM_OFFSET_Y_CM':'20'}),
    ('x-right-yaw90',{'AIM_OFFSET_X_CM':'20'}),
    ('x-right-pitch90',{'AIM_OFFSET_X_CM':'20'}),
    ('y-up-roll90',{'AIM_OFFSET_Y_CM':'20'}),
    ('y-up-upright-tag',{'AIM_OFFSET_Y_CM':'20'}),
    ('pitch0',{'CAMERA_PITCH_DEG':'0'}),('pitch90',{'CAMERA_PITCH_DEG':'90'}),
    ('pitch-minus45',{'CAMERA_PITCH_DEG':'-45'}),('invalid-pitch',{'CAMERA_PITCH_DEG':'Double.NaN'}),
    *[(name,{'AIM_OFFSET_Z_CM':'20'}) for name in ('z-forward','z-roll90','z-pitch90','z-roll90-yaw90','z-roll180')],
    ('invalid-z',{'AIM_OFFSET_Z_CM':'Double.NaN'})]
results=[]
for label,changes in variants:
    text=original
    settings={'AIM_OFFSET_X_CM':'0','AIM_OFFSET_Y_CM':'0','AIM_OFFSET_Z_CM':'0','CAMERA_PITCH_DEG':'45','AIM_DEADBAND_DEG':'0.2',**changes}
    for key,value in settings.items():
        text,count=re.subn(rf'(private\s+static\s+final\s+double\s+{key}\s*=\s*)[^;]+;',rf'\g<1>{value};',text)
        if count!=1:
            raise AssertionError(f'{key} declarations: {count}')
    with tempfile.TemporaryDirectory(prefix='ftc-aimpoint-',dir=SCRATCH) as work:
        work=Path(work)
        (work/'Subcode.java').write_text(text,encoding='utf-8')
        sources=[*(HERE/'fixtures').rglob('*.java'),work/'Subcode.java',SOURCE.with_name('Shooter.java'),HERE/'AimPointBehaviorTest.java',HERE/'AimPointConfigTest.java']
        compiled=subprocess.run([str(JDK/'javac.exe'),'-encoding','UTF-8','-d',str(work),*map(str,sources)],capture_output=True,text=True,encoding='utf-8',errors='replace')
        if compiled.returncode:
            results.append({'name':label+'/compile','ok':False,'error':compiled.stdout+compiled.stderr})
            break
        classname='AimPointBehaviorTest' if label=='default' else 'AimPointConfigTest'
        ran=subprocess.run([str(JDK/'java.exe'),'-ea','-cp',str(work),classname,label],capture_output=True,text=True,encoding='utf-8',errors='replace',timeout=30)
        parsed=[]
        for line in ran.stdout.splitlines():
            if line.startswith(('PASS\t','FAIL\t')):
                status,name,*error=line.split('\t',2)
                parsed.append({'name':label+'/'+name,'ok':status=='PASS',**({'error':error[0]} if error else {})})
        declared=[int(line.split('\t')[1]) for line in ran.stdout.splitlines() if line.startswith('CASES\t')]
        assert declared==[len(parsed)],(ran.stdout,ran.stderr)
        assert not ran.returncode,(ran.stdout,ran.stderr)
        results.extend(parsed)
assert len({r['name'] for r in results})==len(results)
report={'total':len(results),'passed':sum(r['ok'] for r in results),'failed':sum(not r['ok'] for r in results),'results':results}
(HERE/'aimpoint_results.json').write_text(json.dumps(report,indent=2,ensure_ascii=False),encoding='utf-8')
for r in results: print(('PASS ' if r['ok'] else 'FAIL ')+r['name']+(': '+r['error'] if 'error' in r else ''))
print({k:report[k] for k in ('total','passed','failed')})
raise SystemExit(bool(report['failed']))

