"""Fetch attributed public model/test data. No camera access or executable install."""
import hashlib
import json
import re
from pathlib import Path
from urllib.request import Request, urlopen

ROOT = Path(__file__).resolve().parent
MODEL_SHA = '4b82da9944b88577175ee23a459dce2e26e6e4be573def65b1055dc2d9720186'


def get(url):
    with urlopen(Request(url, headers={'User-Agent': 'MIRS2601-camera-preview'}), timeout=30) as response:
        data = response.read(12*1024*1024+1)
    if len(data) > 12*1024*1024:
        raise ValueError('Unexpected asset size')
    return data


def main():
    commit = json.loads(get('https://api.github.com/repos/opencv/opencv_zoo/commits/main'))['sha']
    assert re.fullmatch('[0-9a-f]{40}', commit)
    base = f'https://raw.githubusercontent.com/opencv/opencv_zoo/{commit}/models/object_detection_nanodet/'
    urls = {
        'nanodet.py': base+'nanodet.py',
        'LICENSE-NANODET': base+'LICENSE',
        'assets/nanodet.onnx': f'https://media.githubusercontent.com/media/opencv/opencv_zoo/{commit}/models/object_detection_nanodet/object_detection_nanodet_2022nov.onnx',
        'assets/test-basketball.png': 'https://raw.githubusercontent.com/opencv/opencv/4.x/samples/data/basketball1.png',
        'assets/LICENSE-TEST-IMAGE': 'https://raw.githubusercontent.com/opencv/opencv/4.x/LICENSE',
    }
    records = {}
    for name, url in urls.items():
        data = get(url)
        digest = hashlib.sha256(data).hexdigest()
        if name.endswith('.onnx'):
            assert digest == MODEL_SHA and len(data) == 3800954
        path = ROOT/name
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_bytes(data)
        records[name] = {'url': url, 'sha256': digest, 'bytes': len(data)}
    (ROOT/'model-provenance.json').write_text(json.dumps({'opencv_zoo_commit': commit, 'files': records}, indent=2))
    print('Assets ready; SHA256 verified:', MODEL_SHA)


if __name__ == '__main__':
    main()
