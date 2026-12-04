"""Fetch only the two official models referenced by the provided file."""
import hashlib
import json
import os
from pathlib import Path
import socket
import time

ROOT=Path(__file__).resolve().parent
os.environ['MIRS_MODEL_DIR']=str(ROOT/'assets')
socket.setdefaulttimeout(30)
import person_detect as original

records=[]
for url in [original.POSE_URL,original.FACE_URL]:
    path=Path(original.ensure_model(url))
    records.append(dict(url=url,filename=path.name,bytes=path.stat().st_size,
                        sha256=hashlib.sha256(path.read_bytes()).hexdigest()))
(ROOT/'model-provenance.json').write_text(json.dumps(dict(observed_at_unix=time.time(),models=records),indent=2))
print('OFFICIAL_MODELS_READY',[(r['filename'],r['bytes']) for r in records])
