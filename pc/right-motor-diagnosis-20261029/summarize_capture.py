"""Summarize passive output telemetry; does not publish or control motors."""
import collections,json,sys
from pathlib import Path

folder=Path(sys.argv[1]) if len(sys.argv)>1 else Path(__file__).resolve().parent/'pi-verification'
captures=sorted(folder.glob('capture-*.jsonl'))
for path in captures:
    rows=[]
    for line in path.read_text(encoding='utf-8').splitlines():
        try:rows.append(json.loads(line))
        except json.JSONDecodeError:continue
    diag=[r['data'] for r in rows if r['kind']=='diag' and len(r['data'])>=13]
    active=[d for d in diag if any(abs(d[i])>1e-6 for i in (3,4,6,7,8,9))]
    safe=[r['data'] for r in rows if r['kind']=='safe' and any(abs(v)>1e-6 for v in r['data'])]
    report={'file':path.name,'diagnostic_samples':len(diag),'active_diagnostic_samples':len(active),
            'active_safe_commands':dict(collections.Counter(str(x) for x in safe)),
            'attach_pairs':sorted({(d[10],d[11]) for d in diag}),
            'firmware_encoder_modes':sorted({d[12] for d in diag})}
    if active:
        names={3:'left_wheel_request_mps',4:'right_wheel_request_mps',6:'left_signed_pwm',
               7:'right_signed_pwm',8:'left_duty_register',9:'right_duty_register'}
        report['active_ranges']={name:[min(d[i] for d in active),max(d[i] for d in active)]
                                 for i,name in names.items()}
        report['right_directions']={direction:sum(1 for d in active if sign*d[4]>1e-6)
                                    for direction,sign in [('forward',1),('reverse',-1)]}
        report['right_requested_but_zero_duty_samples']=sum(1 for d in active if abs(d[4])>1e-6 and d[9]==0)
        report['last_diagnostic']=diag[-1]
    report['note']='Duty registers are ESP32 internal settings, not measured GPIO waveforms or motor voltage.'
    (folder/(path.stem+'-analysis.json')).write_text(json.dumps(report,ensure_ascii=False,indent=2),encoding='utf-8')
    print(json.dumps(report,ensure_ascii=False,indent=2))
