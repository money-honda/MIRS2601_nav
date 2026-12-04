Mobile mapping preparation, 2026-10-07.
Motor battery physically disconnected, confirmed by user. No cmd_vel publisher. ESP diagnostics last PWM/duty zero.
Reuses active single sllidar_node and micro-ROS agent. Requires odometry_publisher verified against stationary encoders before use.
Geometry arguments laser_x/laser_y/laser_z are mandatory measurements in metres from crawler contact midpoint (base_link on floor) to laser scan origin. x forward, y left, z up. Yaw pi is provisional from the front-box differential test; verify front and left targets before moving mapping.
Before starting mapping.launch.py, stop the stationary-only slam_toolbox (params in tools/stationary-mapping), otherwise laser gets conflicting map/base parents. No launch executed yet and no base_link->laser TF invented.
Mapping SLAM uses map->odom->base_link->laser and installed async lifecycle launch. Does not start navigation, command publisher, parameter publisher, another LiDAR driver or another agent.
Stationary verification found encoder left -1777->-2444 and right 2->1 over approx12s. Zero duty at end. Whether robot was moved is awaiting user confirmation. Odometry has been stopped until stationary signal validity is established. Do not mask this by synthetic zero odometry or a deadband.
