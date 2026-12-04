import hashlib,json,zipfile,shutil
from pathlib import Path

root=Path(__file__).resolve().parent
files=('robot_geometry.py','navigation_policy.py','front_obstacle_logic.py','front_obstacle_stop.py','live_scan_safety.py',
       'pin_nav_core.py','pin_navigation.py','dynamic_map.py','scan_projection.py',
       'live-map.html','map_view.js','serve_live_map_windows.py','apply_navigation_update_20261015.py',
       'MIRS-navigation-update-20261015.md','test_navigation_policy.py','test_pin_nav_core.py',
       'test_navigation_simulation.py','test_pin_ui.js','test_map_view.js','test_front_obstacle_stop.py',
       'test_front_stop_ros.py','test_pin_navigation_ros.py','ros_test_transport.py',
       'test_apply_navigation_update.py','build_navigation_update.py','test_scan_dropout.py','test_scan_dropout_fixture.json','test_nav_tf_timing.py',
       'test_nav_localization_watchdog_ros.py','params-lidar-pose-20261013.yaml','fix_slam_tf_publication.py',
       'test_navigation_cruise.py','test_guard_cruise.py','MIRS-navigation-cruise-20261015.md',
       'test_short_reverse.py','MIRS-short-reverse-20261016.md',
       'test_navigation_spec_20261016.py','test_long_goal_preview_ros.py',
       'apply_spec_runtime_20261016.py','verify_spec_readonly_20261016.py',
       'MIRS-navigation-spec-20261016.md')
manifest={'version':'20261016-navigation-v5','sha256':{name:hashlib.sha256((root/name).read_bytes()).hexdigest() for name in files}}
(root/'navigation-update-manifest.json').write_text(json.dumps(manifest,ensure_ascii=False,indent=2)+'\n',encoding='utf8')
with zipfile.ZipFile(root/'navigation-update-20261016-v5.zip','w',zipfile.ZIP_DEFLATED) as package:
    for name in files+('navigation-update-manifest.json',):package.write(root/name,name)
shutil.copy2(root/'navigation-update-20261016-v5.zip',root/'navigation-update-latest.zip')
print('Prepared navigation-update-20261016-v5.zip; source files only, no maps or credentials')
