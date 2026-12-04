"""Read-only prerequisite check; does not open the camera or contact the robot."""
import argparse
import hashlib
import importlib.util
import json
from pathlib import Path
from mental_detect_adapter import instrument


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--source', required=True)
    a = p.parse_args()
    source = Path(a.source).resolve()
    report = {'source': str(source), 'source_exists': source.is_file(),
              'config_exists': (source.parent / 'config.py').is_file()}
    if source.is_file():
        try:
            instrument(source.read_text(encoding='utf-8-sig'), str(source))
            report['source_hook_compatible'] = True
        except ValueError as exc:
            report['source_hook_compatible'] = False
            report['error'] = str(exc)
        report['source_sha256'] = hashlib.sha256(source.read_bytes()).hexdigest()
    report['packages'] = {name: importlib.util.find_spec(name) is not None
                          for name in ('cv2', 'numpy', 'mediapipe', 'hsemotion_onnx', 'onnxruntime', 'matplotlib')}
    print(json.dumps(report, ensure_ascii=False, indent=2))
    return 0 if report.get('source_hook_compatible') and report['config_exists'] and all(report['packages'].values()) else 1


if __name__ == '__main__':
    raise SystemExit(main())
