import math
from types import SimpleNamespace as S
from scan_projection import project_scan

# The same wall point must stay at (2, 0) before and after a 90-degree robot turn.
scan_forward = S(ranges=[2.0], range_min=.1, range_max=10, angle_min=0, angle_increment=0)
scan_turned = S(ranges=[2.0], range_min=.1, range_max=10, angle_min=-math.pi/2, angle_increment=0)
before = project_scan(scan_forward, {'x': 0, 'y': 0, 'a': 0})[0]
after = project_scan(scan_turned, {'x': 0, 'y': 0, 'a': math.pi/2})[0]
assert math.dist(before, after) < 1e-10
assert math.dist(after, [2, 0]) < 1e-10
scan_translated = S(ranges=[1.0], range_min=.1, range_max=10, angle_min=0, angle_increment=0)
assert math.dist(project_scan(scan_translated, {'x': 1, 'y': 0, 'a': 0})[0], before) < 1e-10
invalid = S(ranges=[float('inf'), 0, float('nan')], range_min=.1, range_max=10, angle_min=0, angle_increment=0)
assert project_scan(invalid, {'x': 0, 'y': 0, 'a': 0}) == []
print('PASS: fixed wall after 90-degree turn and translation; invalid returns excluded')
