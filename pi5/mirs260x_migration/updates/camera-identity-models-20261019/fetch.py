import urllib.request,json,hashlib
from pathlib import Path
p=Path(__file__).resolve().parent
commit=json.load(urllib.request.urlopen('https://api.github.com/repos/opencv/opencv_zoo/commits/main',timeout=20))['sha']
base='models/face_recognition_sface/'
name='face_recognition_sface_2021dec.onnx'
raw='https://raw.githubusercontent.com/opencv/opencv_zoo/'+commit+'/'+base
pointer=urllib.request.urlopen(raw+name,timeout=20).read().decode()
sha=next(x.split('sha256:')[1] for x in pointer.splitlines() if x.startswith('oid sha256:'))
size=int(next(x.split()[1] for x in pointer.splitlines() if x.startswith('size ')))
url='https://media.githubusercontent.com/media/opencv/opencv_zoo/'+commit+'/'+base+name
with urllib.request.urlopen(url,timeout=30) as r:(p/(name+'.part')).write_bytes(r.read())
data=(p/(name+'.part')).read_bytes();assert len(data)==size;assert hashlib.sha256(data).hexdigest()==sha
(p/(name+'.part')).rename(p/name)
(p/'LICENSE-SFACE').write_bytes(urllib.request.urlopen(raw+'LICENSE',timeout=20).read())
(p/'sface-provenance.json').write_text(json.dumps(dict(commit=commit,url=url,filename=name,sha256=sha,bytes=size),indent=2))
print('SFACE_READY',size,sha,flush=True)
