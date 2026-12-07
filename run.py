"""Start the person approach trial from the repository top: python3 run.py

Drives by default (search, 2 s gaze check, approach). Other options are those of
pi5/attention-look-around-20261121/run.py; --check runs the camera only (no motion), --demo without devices.
ROS 2 is set up here, so no source/export is needed beforehand.
"""
import os
from pathlib import Path
import sys

TRIAL = Path(__file__).resolve().parent / 'pi5/attention-look-around-20261121/run.py'
RUNTIME = '/home/mirs2601/mirs260x_migration'  # ROS 2 install, logs, camera models (not in this repository)

args = sys.argv[1:]
if '--check' in args:
    args.remove('--check')  # the trial's own default: camera only, no motion
elif not {'--demo', '--drive', '-h', '--help'} & set(args):
    args.insert(0, '--drive')

os.chdir(RUNTIME)
os.execvp('bash', ['bash', '-ec',
                   'source /opt/ros/jazzy/setup.bash && source install/setup.bash && '
                   'export ROS_DOMAIN_ID=90 RMW_IMPLEMENTATION=rmw_fastrtps_cpp '
                   'FASTRTPS_DEFAULT_PROFILES_FILE="$PWD/tools/lidar-tailscale/fastdds.xml" && '
                   'exec python3 "$@"', 'run', str(TRIAL), *args])
