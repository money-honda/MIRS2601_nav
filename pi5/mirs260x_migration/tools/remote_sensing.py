"""LiDAR, SLAM and camera run on the Jetson when tools/remote_sensing.flag exists (see jetson/README.md)."""
from pathlib import Path

REMOTE = Path(__file__).with_name('remote_sensing.flag').exists()
