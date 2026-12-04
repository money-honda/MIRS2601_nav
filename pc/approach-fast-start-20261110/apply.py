import ast,hashlib,json,sys
from pathlib import Path
root=Path('/home/mirs2601/mirs260x_migration');sys.path.insert(0,str(root/'tools'))
from reload_motion import wait_zero_output
p=root/'updates/one-look-approach-20261110';f=p/'run_once.py';m=p/'trial-source-hashes.json'
hashes=json.loads(m.read_text())
for name,digest in hashes.items():assert hashlib.sha256((root/name).read_bytes()).hexdigest()==digest,name
old=f.read_text();new=old
new=new.replace("    spin(4.)\n    assert fresh('controller')", "    deadline=time.monotonic()+6\n    while time.monotonic()<deadline:\n        spin(.02)\n        if fresh('controller'):break\n    assert fresh('controller')",1)
new=new.replace("    spin(5.)  # Allow the new controller to discover the scan publishers.\n", "    latest.pop('controller',None)  # Require status from the replacement process.\n",1)
new=new.replace("            if reasons:print('開始待ち: '+' / '.join(reasons),flush=True)","            if reasons:print('開始待ち: '+' / '.join(reasons),flush=True)",1)
start=new.index("        if s and s.get('motion_capable') and person_ready()")
end=new.index("    deadline=time.monotonic()+10;stable=0",start)
new=new[:start]+'''        if s and s.get('motion_capable') and person_ready() and guard_ready() and node.count_publishers('/cmd_vel')==0:
            result=call('preview')
            if result.success:break
            # A refused preview never arms motion. Recheck a fresh face/scan pair.
            print('距離の確認待ち: '+result.message,flush=True)
            spin(.1)
    else:raise RuntimeError('開始条件を満たしていません: '+' / '.join(preflight_reasons())+' / 人物方向の距離を確認できませんでした')
'''+new[end:]
ast.parse(new)
# Structural tests ensure the supervisor and all motion safety gates remain.
assert 'spin(4.)' not in new and 'spin(5.)' not in new
assert new.index("result=call('preview')")<new.index('if result.success:break')<new.index("result=call('start')")
assert new.count("result=call('start')")==1
for gate in ["and person_ready() and guard_ready()",'stable>=2',"age_ok(detail.get('scan_age_s'),.25)","call('heartbeat')",'1.30<s.get',"wait_zero_output()"]:assert gate in new,gate
wait_zero_output()
state=json.loads((root/'updates/person-approach-trial-20261110/launch.json').read_text())
assert b'--enable-motion' not in Path('/proc',str(state['approach']['pid']),'cmdline').read_bytes().split(b'\0')
backup=p/'run_once.before-fast-start-20261110.py';assert not backup.exists();backup.write_text(old)
(p/'trial-source-hashes.before-fast-start-20261110.json').write_text(m.read_text())
f.write_text(new);hashes[str(f.relative_to(root))]=hashlib.sha256(f.read_bytes()).hexdigest();m.write_text(json.dumps(hashes,indent=2)+'\n')
wait_zero_output()
print('FAST_START_APPLIED: structural checks passed; preview-only; zero verified; no motion')
