import hashlib,json,py_compile
from pathlib import Path
root=Path('/home/mirs2601/mirs260x_migration')
p=root/'updates/one-look-approach-20261110'
runner=p/'run_once.py';manifest=p/'trial-source-hashes.json'
hashes=json.loads(manifest.read_text())
for name,digest in hashes.items():
    assert hashlib.sha256((root/name).read_bytes()).hexdigest()==digest,name
old=runner.read_text()
insert='''def preflight_reasons():
    reasons=[]
    g=fresh('guard');p=fresh('person');s=fresh('controller')
    if not s or not s.get('motion_capable'):reasons.append('走行処理の準備待ち')
    if not g:reasons.append('LiDAR監視状態が届いていません')
    else:
        if not age_ok(g.get('scan_age_s'),.35):reasons.append('LiDARの点群が古い: '+str(g.get('scan_age_s'))+'秒。USB・補助電源とLiDAR処理を確認してください')
        elif g.get('scan_reason')!='clear':reasons.append('前方の点群判定: '+str(g.get('scan_reason')))
        if g.get('latched'):reasons.append('停止が保持されています')
        if g.get('scan_health_source')!='verified_raw':reasons.append('点群の検証待ち')
    if not person_ready():reasons.append('P02の初回確認待ち。対象の方が一度カメラを向いてください')
    if node.count_publishers('/cmd_vel')!=0:reasons.append('別の走行指令が存在します')
    return reasons

'''
assert old.count('try:\n    spin(4.)')==1
new=old.replace('try:\n    spin(4.)',insert+'try:\n    spin(4.)',1)
new=new.replace('deadline=time.monotonic()+12\n    while',"print('開始確認中。P02の方は一度カメラを向いてください。点群も確認します。',flush=True)\n    report['preflight_checks']=[];last_notice=0.\n    deadline=time.monotonic()+30\n    while",1)
new=new.replace("        s=fresh('controller')\n        if s and s.get('motion_capable')", "        s=fresh('controller')\n        if time.monotonic()-last_notice>=1.:\n            reasons=preflight_reasons()\n            report['preflight_checks'].append({'at':time.time(),'reasons':reasons})\n            if reasons:print('開始待ち: '+' / '.join(reasons),flush=True)\n            last_notice=time.monotonic()\n        if s and s.get('motion_capable')",1)
new=new.replace("else:raise RuntimeError('Fresh confirmed person / clear scan conditions not met')","else:raise RuntimeError('開始条件を満たしていません: '+' / '.join(preflight_reasons()))",1)
assert new!=old and 'time.monotonic()+30' in new
backup=p/'run_once.before-preflight-20261110.py'
assert not backup.exists()
backup.write_text(old)
(p/'trial-source-hashes.before-preflight-20261110.json').write_text(manifest.read_text())
temp=p/'run_once.preflight.tmp.py';temp.write_text(new);py_compile.compile(str(temp),doraise=True)
temp.replace(runner)
hashes[str(runner.relative_to(root))]=hashlib.sha256(runner.read_bytes()).hexdigest()
manifest.write_text(json.dumps(hashes,indent=2)+'\n')
print('RUNNER_DIAGNOSTICS_UPDATED; motion thresholds unchanged; no motion started')
