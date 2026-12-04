#!/usr/bin/env python3
"""Check isolated Nav2 readiness without sending movement commands."""
import json
import time
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from lifecycle_msgs.srv import GetState
from nav_msgs.msg import OccupancyGrid
from nav2_msgs.action import NavigateToPose, ComputePathToPose
from geometry_msgs.msg import PoseStamped
from rclpy.action import ActionClient
from tf2_ros import Buffer, TransformListener

rclpy.init()
n = Node('offline_verifier')
grid = []
qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                 reliability=ReliabilityPolicy.RELIABLE)
n.create_subscription(OccupancyGrid, '/map', lambda msg: grid.append(msg), qos)
buffer = Buffer()
listener = TransformListener(buffer, n)
action = ActionClient(n, NavigateToPose, '/navigate_to_pose')
names = ['map_server', 'controller_server', 'smoother_server', 'planner_server',
         'behavior_server', 'bt_navigator', 'waypoint_follower', 'velocity_smoother']
states = {}
for name in names:
    c = n.create_client(GetState, '/' + name + '/get_state')
    if c.wait_for_service(timeout_sec=10):
        f = c.call_async(GetState.Request())
        rclpy.spin_until_future_complete(n, f, timeout_sec=10)
        if f.done() and f.result():
            states[name] = f.result().current_state.label
deadline = time.monotonic() + 15
while time.monotonic() < deadline and (not grid or not buffer.can_transform('map', 'laser', rclpy.time.Time())):
    rclpy.spin_once(n, timeout_sec=0.2)
topics = dict(n.get_topic_names_and_types())
result = {'states': states, 'map': [grid[-1].info.width, grid[-1].info.height] if grid else None,
          'map_to_laser': buffer.can_transform('map', 'laser', rclpy.time.Time()),
          'navigate_to_pose_available': action.wait_for_server(timeout_sec=5),
          'velocity_topics': {k: topics.get(k) for k in ['/cmd_vel_nav', '/cmd_vel']}}
path_result = {'tested': False}
if grid:
    m = grid[-1]
    w, h = m.info.width, m.info.height
    cells = None
    # Choose two nearby positions inside a clear block of the saved map.
    for y in range(12, h - 12, 5):
        for x in range(12, w - 12, 5):
            if all(m.data[yy*w+xx] == 0 for yy in range(y-10, y+11)
                   for xx in range(x-10, x+11)):
                cells = [(x, y), (x+2, y)]
                break
        if cells:
            break
    if cells:
        planner = ActionClient(n, ComputePathToPose, '/compute_path_to_pose')
        if planner.wait_for_server(timeout_sec=5):
            poses = []
            for x, y in cells:
                p = PoseStamped()
                p.header.frame_id = 'map'
                p.header.stamp = n.get_clock().now().to_msg()
                p.pose.position.x = m.info.origin.position.x + (x+0.5)*m.info.resolution
                p.pose.position.y = m.info.origin.position.y + (y+0.5)*m.info.resolution
                p.pose.orientation.w = 1.0
                poses.append(p)
            goal = ComputePathToPose.Goal()
            goal.start, goal.goal = poses
            goal.use_start = True
            goal.planner_id = 'GridBased'
            f = planner.send_goal_async(goal)
            rclpy.spin_until_future_complete(n, f, timeout_sec=10)
            if f.done() and f.result() and f.result().accepted:
                done = f.result().get_result_async()
                rclpy.spin_until_future_complete(n, done, timeout_sec=15)
                if done.done() and done.result():
                    r = done.result()
                    path_result = {'tested': True, 'status': r.status, 'poses': len(r.result.path.poses)}
result['planning_only'] = path_result
ok = len(states) == len(names) and all(s == 'active' for s in states.values())
ok = ok and bool(grid) and result['map_to_laser'] and result['navigate_to_pose_available']
ok = ok and all(result['velocity_topics'][k] == ['geometry_msgs/msg/Twist'] for k in result['velocity_topics'])
ok = ok and path_result.get('status') == 4 and path_result.get('poses', 0) > 0
result['passed'] = bool(ok)
print(json.dumps(result, indent=2))
n.destroy_node()
rclpy.shutdown()
raise SystemExit(0 if ok else 1)
