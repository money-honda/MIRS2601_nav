"""Prepare an offline candidate from the latest saved dependencies, never Pi."""
from pathlib import Path
import hashlib
import json
import shutil

HERE = Path(__file__).resolve().parent
SAVED = HERE.parent / 'sweep_space_fix_20261022/after'
CANDIDATE = HERE / 'candidate'
CANDIDATE.mkdir(exist_ok=True)

dependencies = ('self_filter_model.py', 'live_scan_safety.py', 'navigation_policy.py',
                'pin_nav_core.py', 'front_obstacle_stop.py')
for name in dependencies:
    shutil.copyfile(SAVED / name, CANDIDATE / name)

policy = CANDIDATE / 'navigation_policy.py'
text = policy.read_text(encoding='utf-8')
assert text.count('POLICY_VERSION = 7') == 1
policy.write_text(text.replace('POLICY_VERSION = 7', 'POLICY_VERSION = 8'), encoding='utf-8', newline='\n')

data = json.loads((SAVED / 'self_filter_config.json').read_text(encoding='utf-8'))
lx, ly, _ = data['laser_pose']
data['posts'] = [dict(name=name, x=lx+x, y=ly+y, width=.02, depth=.02,
                      orientation_unknown=True, mask_shape='circle')
                 for name, x, y in (('front_left_frame_post', .25, .25),
                                    ('front_right_frame_post', .25, -.25),
                                    ('rear_left_frame_post', -.25, .25),
                                    ('rear_right_frame_post', -.25, -.25))]
data['calibration_note'] = (
    '2026-10-27 user: centred LiDAR and aligned 500mm square frame, four 20mm '
    'square corner pillars, centred 750mm acrylic disk. Nominal corner centres '
    'are +/-250mm relative to the LiDAR translation in base_link. Preserve '
    'existing laser TF. Retain 15mm tolerance and unknown pillar yaw, giving '
    'a 29.142mm circular mask radius; no old 120mm boxes. Removed hits remain '
    'NaN and post shadows unobserved. Raw stationary scan validation pending.'
)
(CANDIDATE / 'self_filter_config.json').write_text(json.dumps(data, ensure_ascii=False, indent=2)+'\n', encoding='utf-8')
(CANDIDATE / 'self_filter_disabled.json').write_text('{"enabled": false}\n', encoding='utf-8')

before = {name: hashlib.sha256((SAVED / name).read_bytes()).hexdigest()
          for name in (*dependencies, 'robot_geometry.py', 'front_obstacle_logic.py', 'self_filter_config.json')}
(HERE / 'saved-baseline-sha256.json').write_text(json.dumps(before, indent=2)+'\n', encoding='utf-8')
print('Prepared saved-baseline candidate; no Pi files changed.')
