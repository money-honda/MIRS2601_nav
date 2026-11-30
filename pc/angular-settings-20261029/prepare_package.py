import difflib,hashlib,json,zipfile
from pathlib import Path

here=Path(__file__).resolve().parent
changed=['tools/motion_settings.py','tools/navigation_policy.py','tools/pin_nav_core.py',
         'tools/front_obstacle_stop.py','tools/pin_navigation.py']
baseline=json.loads((here/'before/baseline.json').read_text(encoding='utf-8'))
manifest={'files':{},'expected_before':baseline['hashes']}
diff=[]
for name in changed:
    old=(here/'before'/name).read_bytes();new=(here/'candidate'/name).read_bytes()
    assert hashlib.sha256(old).hexdigest()==baseline['hashes'][name]
    manifest['files'][name]=hashlib.sha256(new).hexdigest()
    diff.extend(difflib.unified_diff(old.decode().splitlines(True),new.decode().splitlines(True),
                                   fromfile='before/'+name,tofile='after/'+name))
(here/'change.diff').write_text(''.join(diff),encoding='utf-8')
(here/'manifest.json').write_text(json.dumps(manifest,indent=2),encoding='utf-8')
with zipfile.ZipFile(here/'update.zip','w',zipfile.ZIP_DEFLATED) as z:
    for name in changed:z.write(here/'candidate'/name,'candidate/'+name)
    for name in ('manifest.json','test_motion_settings.py','apply_update.py'):
        z.write(here/name,name)
print('Prepared update.zip:',len(changed),'production files')
