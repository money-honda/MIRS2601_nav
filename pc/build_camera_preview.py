import hashlib,json,zipfile
from pathlib import Path
ROOT=Path(__file__).resolve().parent
SOURCE=ROOT/'camera_preview_20261019'
files={p.relative_to(SOURCE).as_posix():p.read_bytes() for p in SOURCE.rglob('*')
       if p.is_file() and '__pycache__' not in p.parts and p.name not in ('test-result.json','release-manifest.json')}
manifest={'version':'camera-preview-20261019-v2','motion_enabled':False,'image_recording':False,
          'sha256':{name:hashlib.sha256(data).hexdigest() for name,data in sorted(files.items())}}
with zipfile.ZipFile(ROOT/'camera-preview-20261019-v2.zip','w',zipfile.ZIP_DEFLATED) as z:
    for name,data in files.items():z.writestr(name,data)
    z.writestr('release-manifest.json',json.dumps(manifest,indent=2))
print('Camera preview packaged:',len(files),'files')
