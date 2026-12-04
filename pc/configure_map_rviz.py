from pathlib import Path
import yaml
root = Path('/home/money/lidar-pc-view')
config = yaml.safe_load((root / 'lidar.rviz').read_text())
manager = config['Visualization Manager']
manager['Global Options']['Fixed Frame'] = 'map'
manager['Displays'].insert(1, {'Class': 'rviz_default_plugins/Map', 'Name': 'Map', 'Enabled': True, 'Value': True, 'Alpha': 0.8, 'Color Scheme': 'map', 'Draw Behind': True, 'Topic': {'Value': '/map', 'Depth': 1, 'History Policy': 'Keep Last', 'Reliability Policy': 'Reliable', 'Durability Policy': 'Transient Local'}})
manager['Displays'].append({'Class': 'rviz_default_plugins/Axes', 'Name': 'Robot position', 'Enabled': True, 'Value': True, 'Reference Frame': 'base_link', 'Length': 0.5, 'Radius': 0.025})
manager['Views']['Current'].update({'Scale': 45, 'X': 0, 'Y': -3})
(root / 'mapping.rviz').write_text(yaml.safe_dump(config, sort_keys=False))
