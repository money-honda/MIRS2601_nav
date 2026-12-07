"""Camera-only diagnosis. Never moves the robot. Prints why a person drops out, one line per poll.

python3 camera_diag.py --seconds 40 [--stress-url https://<server>:8443/ --stress-ca cert.pem]
Pass the stress options to also load the camera as in the real trial (1920x1080 face following, uploads).
"""
import argparse
from collections import Counter
import json
from pathlib import Path
import time
from types import SimpleNamespace

from run import DEFAULT_ROOT, HTTP, camera, stress_node


def poll(port):
    try:
        with HTTP.open(f'http://127.0.0.1:{port}/target-status', timeout=.5) as response:
            return json.loads(response.read(65537))
    except (OSError, ValueError):
        return None


def describe(status, now):
    if not isinstance(status, dict):
        return 'no_status'
    if status.get('fresh') is not True or status.get('detection_fresh') is not True:
        return 'not_fresh'
    age = now - status.get('detection_stamp', 0)
    people = status.get('people') or []
    if not people:
        return f'no_person age={age:.2f}'
    parts = []
    for p in people:
        box = p.get('face_bbox_xywh') or [0, 0, 0, 0]
        parts.append(f"{p.get('person_id')}:{p.get('identity_state')} yaw={p.get('head_yaw_deg', 0):.0f} "
                     f"pitch={p.get('head_pitch_deg', 0):.0f} face={box[2]:.0f}px")
    return f'n={len(people)} age={age:.2f} ' + ' | '.join(parts)


def main():
    cli = argparse.ArgumentParser()
    cli.add_argument('--seconds', type=float, default=40)
    cli.add_argument('--root', type=Path, default=DEFAULT_ROOT)
    cli.add_argument('--camera-port', type=int, default=8786)
    cli.add_argument('--stress-url')
    cli.add_argument('--stress-seconds', type=float, default=1.8)
    cli.add_argument('--stress-threshold', type=float, default=66.)
    cli.add_argument('--stress-capture', default='1920x1080')
    cli.add_argument('--stress-ca', type=Path)
    args = cli.parse_args()
    args.search_only = False
    args.root = args.root.resolve()
    summary = Counter()
    last = None
    with camera(args), stress_node(args):
        end = time.monotonic() + args.seconds
        while time.monotonic() < end:
            line = describe(poll(args.camera_port), time.time())
            kind = line.split(' ')[0] if not line.startswith('n=') else ('one_person' if line.startswith('n=1') else 'several')
            summary[kind] += 1
            if line != last:
                print(f'{time.strftime("%H:%M:%S")} {line}', flush=True)
                last = line
            time.sleep(.2)
    print('--- 集計(0.2秒ごとの確認回数)', dict(summary), flush=True)


if __name__ == '__main__':
    main()
