"""Adjustable recognition gates. Restart camera/approach preview after editing."""
from dataclasses import asdict, dataclass
from pathlib import Path
import argparse
import json
import math
import os

CONFIG_PATH = Path(__file__).with_name('recognition_settings.json')


@dataclass(frozen=True)
class RecognitionSettings:
    face_match_threshold: float = .45
    face_match_margin: float = .08
    enroll_hits: int = 3
    confirm_hits: int = 2
    enrollment_similarity: float = .65
    pose_min_visibility: float = .5
    max_people: int = 3
    min_face_roi_px: int = 60
    min_face_px: int = 32
    min_eye_distance_px: int = 12
    face_yaw_deg: float = 35.
    brightness_min: float = 35.
    brightness_max: float = 235.
    sharpness_min: float = 25.
    approach_yaw_deg: float = 20.
    approach_pitch_deg: float = 25.
    reference_hits: int = 5
    reference_span_s: float = 1.
    reference_width_ratio: float = 1.15
    reference_center_error: float = .25

    def __post_init__(self):
        ranges = {
            'face_match_threshold': (.30, .90), 'face_match_margin': (.01, .30),
            'enroll_hits': (2, 10), 'confirm_hits': (1, 10),
            'enrollment_similarity': (.50, .95), 'pose_min_visibility': (.25, .90),
            'max_people': (1, 3), 'min_face_roi_px': (32, 200),
            'min_face_px': (16, 128), 'min_eye_distance_px': (6, 64),
            'face_yaw_deg': (10, 60), 'brightness_min': (10, 100),
            'brightness_max': (150, 250), 'sharpness_min': (5, 100),
            'approach_yaw_deg': (10, 45), 'approach_pitch_deg': (10, 45),
            'reference_hits': (2, 10), 'reference_span_s': (.3, 3.),
            'reference_width_ratio': (1.05, 1.4), 'reference_center_error': (.1, .5),
        }
        integers = {'enroll_hits', 'confirm_hits', 'max_people', 'min_face_roi_px',
                    'min_face_px', 'min_eye_distance_px', 'reference_hits'}
        for key, (low, high) in ranges.items():
            value = getattr(self, key)
            if type(value) not in (int, float) or not math.isfinite(value) or not low <= value <= high:
                raise ValueError('Invalid recognition setting: ' + key)
            if key in integers and type(value) is not int:
                raise ValueError('Integer required: ' + key)


RELAXED = dict(face_match_threshold=.40, face_match_margin=.05, enroll_hits=2,
    confirm_hits=1, enrollment_similarity=.60, pose_min_visibility=.40,
    max_people=1, min_face_roi_px=48, min_face_px=24, min_eye_distance_px=8,
    face_yaw_deg=50., brightness_min=25., brightness_max=245., sharpness_min=15.,
    approach_yaw_deg=30., approach_pitch_deg=40., reference_hits=3,
    reference_span_s=.6, reference_width_ratio=1.25, reference_center_error=.35)


def load_settings(path=CONFIG_PATH):
    if not path.exists():
        return RecognitionSettings()
    value = json.loads(path.read_text(encoding='utf-8-sig'))
    if not isinstance(value, dict):
        raise ValueError('Recognition settings must be an object')
    return RecognitionSettings(**value)


def save_settings(settings, path=CONFIG_PATH):
    temp = path.with_name('.' + path.name + '.' + str(os.getpid()))
    try:
        with temp.open('x', encoding='utf-8') as stream:
            json.dump(asdict(settings), stream, ensure_ascii=False, indent=2)
            stream.write('\n'); stream.flush(); os.fsync(stream.fileno())
        os.replace(temp, path)
    finally:
        if temp.exists(): temp.unlink()


SETTINGS = load_settings()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('action', choices=('show', 'profile', 'set'))
    parser.add_argument('key', nargs='?')
    parser.add_argument('value', nargs='?')
    args = parser.parse_args()
    result = load_settings()
    if args.action == 'profile':
        if args.key not in ('standard', 'relaxed'): parser.error('Choose standard or relaxed')
        result = RecognitionSettings(**(RELAXED if args.key == 'relaxed' else {}))
    elif args.action == 'set':
        if args.key not in asdict(result) or args.value is None: parser.error('Specify an existing key and JSON number')
        data = asdict(result); data[args.key] = json.loads(args.value)
        result = RecognitionSettings(**data)
    if args.action != 'show':
        save_settings(result)
        print('Saved. Apply with reload_preview.py while stopped; this command does not move the robot.')
    print(json.dumps(asdict(result), ensure_ascii=False, indent=2))


if __name__ == '__main__': main()
