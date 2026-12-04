import json,math,os,signal,subprocess,time
from pathlib import Path
import rclpy
from std_msgs.msg import Int32MultiArray
from nav_msgs.msg import Odometry

os.environ['ROS_DOMAIN_ID']='91'
rclpy.init()
node=rclpy.create_node('initial_yaw_validation')
reports=[]
for index, angle in enumerate((0.0,math.pi/2,-math.pi/2)):
    prefix='/initial_yaw_validation/case_'+str(index)
    samples=[]
    sub=node.create_subscription(Odometry,prefix+'/odom',samples.append,10)
    pub=node.create_publisher(Int32MultiArray,prefix+'/encoder',10)
    log=Path('/home/mirs2601/mirs260x_migration/logs/initial-yaw-validation-case-'+str(index)+'-20261012.log')
    command=['ros2','run','mirs','odometry_publisher','--ros-args','-r','__node:=initial_yaw_case_'+str(index),
             '-r','/encoder:='+prefix+'/encoder','-r','/odom:='+prefix+'/odom','-r','/tf:='+prefix+'/tf',
             '-p','initial_yaw:='+str(angle),'-p','wheel_radius:=0.04','-p','wheel_base:=0.397','-p','count_per_rev:=4096.0']
    with log.open('ab') as output:
        child=subprocess.Popen(command,stdout=output,stderr=subprocess.STDOUT,start_new_session=True)
    try:
        deadline=time.monotonic()+7
        while not samples and time.monotonic()<deadline:
            pub.publish(Int32MultiArray(data=[0,0]))
            rclpy.spin_once(node,timeout_sec=.05)
        if not samples:
            raise RuntimeError('No isolated test odometry')
        before=samples[-1].pose.pose
        deadline=time.monotonic()+1
        while time.monotonic()<deadline:
            pub.publish(Int32MultiArray(data=[4096,4096]))
            rclpy.spin_once(node,timeout_sec=.05)
        after=samples[-1].pose.pose
        observed=[after.position.x-before.position.x,after.position.y-before.position.y]
        expected=[2*math.pi*.04*math.cos(angle),2*math.pi*.04*math.sin(angle)]
        actual_yaw=2*math.atan2(after.orientation.z,after.orientation.w)
        if math.dist(observed,expected)>1e-6 or abs(actual_yaw-angle)>1e-6:
            raise RuntimeError('Coordinate calculation does not match initial yaw')
        reports.append({'initial_yaw_rad':angle,'expected_xy_m':expected,'observed_xy_m':observed,'passed':True})
    finally:
        os.killpg(child.pid,signal.SIGINT)
        child.wait(timeout=5)
        node.destroy_subscription(sub)
        node.destroy_publisher(pub)
report={'all_passed':True,'test_domain':91,'isolated_topics':True,'cases':reports}
path=Path('/home/mirs2601/mirs260x_migration/logs/initial-yaw-validation-20261012.json')
path.write_text(json.dumps(report,indent=2))
print(json.dumps(report))
node.destroy_node()
rclpy.shutdown()
