"""Reproduce the trial assets from official URLs; never downloads user data."""
import hashlib
import json
from pathlib import Path
import socket
import urllib.request

ROOT=Path(__file__).resolve().parent
socket.setdefaulttimeout(30)
import fetch_models  # The two official MediaPipe models, with provenance.

metadata=json.loads((ROOT/'assets/sface-provenance.json').read_text())
assert metadata['filename']=='face_recognition_sface_2021dec.onnx'
assert metadata['url'].startswith('https://media.githubusercontent.com/media/opencv/opencv_zoo/')
target=ROOT/'assets'/metadata['filename']
if not target.exists() or hashlib.sha256(target.read_bytes()).hexdigest()!=metadata['sha256']:
    part=target.with_suffix('.onnx.part')
    with urllib.request.urlopen(metadata['url'],timeout=30) as response:
        part.write_bytes(response.read())
    assert part.stat().st_size==metadata['bytes']
    assert hashlib.sha256(part.read_bytes()).hexdigest()==metadata['sha256']
    part.replace(target)
print('Identity models ready; no images recorded')
