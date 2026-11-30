"""Stationary reset check without any encoder input or motion command."""
import math
import statistics
import time


def scan_difference(first,last):
    if len(first)!=len(last):return None
    pairs=[abs(a-b) for a,b in zip(first,last) if math.isfinite(a) and math.isfinite(b) and a>0 and b>0]
    if len(pairs)<100:return None
    return statistics.median(pairs)


def diagnostics_stopped(rows):
    return len(rows)>=20 and all(len(values)>=13 and values[12]==0. and
        all(math.isfinite(values[i]) and abs(values[i])<=1e-6 for i in (3,4,6,7,8,9))
        for at,values in rows[-20:])


def wait_lidar_stationary():
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from std_msgs.msg import Float64MultiArray
    from sensor_msgs.msg import LaserScan
    from geometry_msgs.msg import Twist
    rclpy.init();node=rclpy.create_node('reset_map_lidar_stationary_check')
    scans=[];diag=[];safe=[]
    subscriptions=[node.create_subscription(LaserScan,'/scan',lambda m:scans.append((time.monotonic(),m.angle_min,m.angle_increment,list(m.ranges))),qos_profile_sensor_data),
        node.create_subscription(Float64MultiArray,'/rc_debug',lambda m:diag.append((time.monotonic(),list(m.data))),10),
        node.create_subscription(Twist,'/cmd_vel_safe',lambda m:safe.append((time.monotonic(),m.linear.x,m.angular.z)),10)]
    begin=time.monotonic()
    try:
        while time.monotonic()-begin<15:
            rclpy.spin_once(node,timeout_sec=.05)
            now=time.monotonic();recent=[s for s in scans if now-s[0]<2.5]
            if node.count_publishers('/cmd_vel'):raise RuntimeError('Stop motion before map reset')
            if not diag or now-diag[-1][0]>.5 or not safe or now-safe[-1][0]>.5:continue
            if not diagnostics_stopped(diag):continue
            if len(safe)<40:continue
            if any(not math.isfinite(v+w) or abs(v)+abs(w)>1e-9 for at,v,w in safe[-40:]):raise RuntimeError('Safe command is not zero')
            if len(recent)<10 or recent[-1][0]-recent[0][0]<2.:continue
            if any(abs(a-b)>1e-8 for a,b in zip(recent[0][1:3],recent[-1][1:3])):continue
            differences=[scan_difference(recent[0][3],row[3]) for row in recent[1:]]
            difference=max(differences) if all(d is not None for d in differences) else None
            if difference is not None and difference<=.01:
                return {'encoder_used':False,'scan_median_difference_m':difference,'scan_samples':len(recent)}
        raise RuntimeError('LiDARで静止を確認できません。機体を止め、点群とESP通信を確認してください')
    finally:node.destroy_node();rclpy.shutdown()
