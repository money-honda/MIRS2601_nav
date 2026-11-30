import sys,argparse
from pathlib import Path
root=Path('/home/mirs2601/mirs260x_migration')
sys.path[:0]=[str(root/'tools/camera_approach'),str(root/'tools')]
import camera_lidar_navigation as m
p=argparse.ArgumentParser();p.add_argument('--enable-motion',action='store_true');args=p.parse_args()
s=m.ApproachSettings(linear_mps=.10,angular_rps=.40,max_duration_s=None,stop_distance_m=1.)
m.rclpy.init();n=m.CameraLidarApproach(m.Configuration.load(root/'tools/camera_approach/config.json'),settings=s,enable_motion=args.enable_motion)
try:m.rclpy.spin(n)
except (KeyboardInterrupt,m.ExternalShutdownException):pass
finally:
 if m.rclpy.ok():n.zero()
 n.destroy_node()
 if m.rclpy.ok():m.rclpy.shutdown()
