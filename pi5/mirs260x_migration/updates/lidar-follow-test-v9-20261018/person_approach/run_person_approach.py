"""Local entry point. `demo` and `test` need neither ROS nor camera nor Pi."""
import argparse
import json
from pathlib import Path
import sys
import unittest
from person_target import Configuration


def main():
    root = Path(__file__).resolve().parent
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest='command', required=True)
    commands.add_parser('demo')
    commands.add_parser('lidar-demo')
    commands.add_parser('test')
    camera = commands.add_parser('camera')
    camera.add_argument('--source', required=True, type=Path)
    camera.add_argument('--output', type=Path, default=root/'person-target.json')
    bridge = commands.add_parser('bridge')
    bridge.add_argument('--input', type=Path, default=root/'person-target.json')
    node = commands.add_parser('node')
    node.add_argument('--config', type=Path, default=root/'person_approach_config.example.json')
    node.add_argument('--enable-motion', action='store_true', help='Explicit hardware mode; measured calibration required')
    lidar = commands.add_parser('lidar-node')
    lidar.add_argument('--config', type=Path, default=root/'lidar_follow_config.json')
    lidar.add_argument('--enable-motion', action='store_true', help='Explicit motion opt-in; start service also required')
    args = parser.parse_args()
    if args.command == 'test':
        suite = unittest.defaultTestLoader.discover(str(root), pattern='test_*.py')
        return 0 if unittest.TextTestRunner(verbosity=2).run(suite).wasSuccessful() else 1
    if args.command in ('demo', 'lidar-demo'):
        if args.command == 'lidar-demo':
            from lidar_follow_demo import run_demo
        else:
            from person_approach_demo import run_demo
        result = run_demo()
        out = root/('lidar-demo-result.json' if args.command == 'lidar-demo' else 'demo-result.json')
        out.write_text(json.dumps(result, ensure_ascii=False, indent=2), encoding='utf-8')
        print(json.dumps(result, ensure_ascii=False, indent=2))
        print('Saved:', out)
    elif args.command == 'camera':
        from camera_runner import run
        run(args.source, args.output.resolve())
    elif args.command == 'bridge':
        from person_target_bridge import main as bridge_main
        bridge_main(args.input.resolve())
    elif args.command == 'node':
        from person_navigation import main as node_main
        node_main(Configuration.load(args.config), args.enable_motion)
    elif args.command == 'lidar-node':
        from lidar_person_tracker import LidarConfiguration
        from lidar_follow_navigation import main as lidar_main
        lidar_main(LidarConfiguration.load(args.config), args.enable_motion)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
