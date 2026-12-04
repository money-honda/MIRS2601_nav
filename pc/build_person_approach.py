"""Package only explicit sources/config examples, never live camera or profiles."""
import hashlib
import json
from pathlib import Path
import zipfile

root = Path(__file__).resolve().parent
files = ['pin_navigation.py', 'pin_nav_core.py', 'navigation_policy.py', 'front_obstacle_stop.py',
         'front_obstacle_logic.py', 'robot_geometry.py', 'live_scan_safety.py', 'scan_projection.py',
         'ros_test_transport.py', 'MIRS-Person.cmd', 'build_person_approach.py']
files += ['person_approach/'+name for name in (
    'person_target.py', 'camera_target_output.py', 'camera_runner.py', 'person_target_bridge.py',
    'person_navigation.py', 'synthetic_scene.py', 'run_person_approach.py', 'person_approach_demo.py',
    'test_person_target.py', 'test_camera_adapter.py', 'ros_person_control_unit.py',
    'ros_person_approach_test.py', 'person_approach_config.example.json', 'README.md')]
manifest = {'version': 'person-approach-local-20261017-v1', 'deployed_to_pi': False,
            'sha256': {name: hashlib.sha256((root/name).read_bytes()).hexdigest() for name in files}}
output = root/'person-approach-local-20261017.zip'
with zipfile.ZipFile(output, 'w', zipfile.ZIP_DEFLATED) as z:
    for name in files: z.write(root/name, name)
    z.writestr('person-approach-manifest.json', json.dumps(manifest, ensure_ascii=False, indent=2))
print(output)
