import json
from pathlib import Path
import numpy as np
state = json.loads(Path(__file__).with_name('live-map-state.json').read_text())
m = state['map']; info = m['info']; origin = info['origin']['position']; res = info['resolution']
cells = np.asarray(m['data']).reshape(info['height'], info['width'])
y, x = np.where(cells >= 50)
walls = np.column_stack((origin['x'] + (x + .5)*res, origin['y'] + (y + .5)*res))
points = np.asarray(state['scan_in_map']['points'])
nearest = np.sqrt(((points[:, None, :] - walls[None, :, :])**2).sum(axis=2).min(axis=1))
print(json.dumps({'projected_points':len(points), 'occupied_cells':len(walls), 'median_distance_to_wall_m':float(np.median(nearest)), 'fraction_within_15cm':float(np.mean(nearest <= .15)), 'method':state['scan_in_map']['method']}))
