"""Prepare the next timing candidate locally. No network or hardware operations."""
from pathlib import Path
import hashlib
import json

HERE = Path(__file__).resolve().parent
WORKSPACE = HERE.parents[2]
SOURCE = WORKSPACE / 'outputs/full-rotation-20261101/timing-adjustment/candidate/tools/timed_rotation.py'
TEST = HERE.parent / 'verification-all/retest-02/test_timing.py'

calibration = '''# Five operator-observed right full-turn trials at command -1 rad/s and PWM60.
# Local empirical least-squares fit near a full turn; not physical angular speed.
# Earlier battery/floor conditions may differ, so this remains provisional.
RIGHT_FULL_TURN_REFERENCE_DEGREES = (343.0, 344.0, 374.0, 353.0, 351.0)
RIGHT_FULL_TURN_REFERENCE_SECONDS = (
    2 * math.pi, 2 * math.pi, 6.584997701847602,
    6.338500461671489, 6.42066620839686)
_RIGHT_MEAN_SECONDS = sum(RIGHT_FULL_TURN_REFERENCE_SECONDS) / len(RIGHT_FULL_TURN_REFERENCE_SECONDS)
_RIGHT_MEAN_DEGREES = sum(RIGHT_FULL_TURN_REFERENCE_DEGREES) / len(RIGHT_FULL_TURN_REFERENCE_DEGREES)
_RIGHT_FIT_SLOPE = (
    sum((t - _RIGHT_MEAN_SECONDS) * (a - _RIGHT_MEAN_DEGREES)
        for t, a in zip(RIGHT_FULL_TURN_REFERENCE_SECONDS, RIGHT_FULL_TURN_REFERENCE_DEGREES)) /
    sum((t - _RIGHT_MEAN_SECONDS) ** 2 for t in RIGHT_FULL_TURN_REFERENCE_SECONDS))
RIGHT_FULL_TURN_SECONDS = _RIGHT_MEAN_SECONDS + (360.0 - _RIGHT_MEAN_DEGREES) / _RIGHT_FIT_SLOPE
'''
source = SOURCE.read_text(encoding='utf-8')
a = source.index('# Two right full-turn trials')
b = source.index('\n\n\nclass TimedRotation:')
candidate = source[:a] + calibration.rstrip() + source[b:]
compile(candidate, 'timed_rotation.py', 'exec')
directory = HERE / 'candidate/tools'
directory.mkdir(parents=True, exist_ok=True)
target = directory / 'timed_rotation.py'
target.write_text(candidate, encoding='utf-8', newline='\n')

test = TEST.read_text(encoding='utf-8')
test = test.replace('test_latest_measurement', 'test_all_five_observations_fit')
test = test.replace('6.584997701847602*360/374.0', '6.456139750779766')
test = test.replace('self.assertAlmostEqual(r.duration,6.338500461671489)',
                    'self.assertAlmostEqual(r.duration,6.456139750779766)')
test = test.replace('[374.]', '[343.,344.,374.,353.,351.]')
test = test.replace('range(64)', 'range(65)').replace('r.command(106.4)', 'r.command(106.5)')
(HERE / 'test_timing.py').write_text(test, encoding='utf-8', newline='\n')

data = {
    'applied': False,
    'trial_started': False,
    'method': 'local_linear_least_squares',
    'reference_pairs': [
        {'seconds': 6.283185307179586, 'degrees': 343.0},
        {'seconds': 6.283185307179586, 'degrees': 344.0},
        {'seconds': 6.584997701847602, 'degrees': 374.0},
        {'seconds': 6.338500461671489, 'degrees': 353.0},
        {'seconds': 6.42066620839686, 'degrees': 351.0},
    ],
    'before_sha256': 'e4ae200cf5ba9f38736aeff20039f210fb13b8babb226361253da40d7a2f2500',
    'candidate_sha256': hashlib.sha256(target.read_bytes()).hexdigest(),
    'previous_seconds': 6.42066620839686,
    'next_seconds': 6.456139750779766,
    'provisional': True,
}
(HERE / 'manifest.json').write_text(json.dumps(data, indent=2), encoding='utf-8')
print('Candidate prepared; no network, deployment or motion performed.')
