"""Domain 92 only: fresh TF must not hide loss of actual SLAM pose estimates."""
import json,os,subprocess,threading,time
from pathlib import Path
from test_pin_navigation_ros import SyntheticRobot,request,wait_for,rclpy


def main():
    rclpy.init();robot=SyntheticRobot();robot.drop_pose=False;real_pose_publisher=robot.pose_pub
    class PoseGate:
        def publish(self,msg):
            if not robot.drop_pose:real_pose_publisher.publish(msg)
    robot.pose_pub=PoseGate()
    thread=threading.Thread(target=rclpy.spin,args=(robot,),daemon=True);thread.start()
    child=subprocess.Popen(['python3',str(Path(__file__).with_name('pin_navigation.py')),'--port','8768'],env=os.environ.copy())
    try:
        wait_for(lambda:request('status').get('guard_fresh'));time.sleep(1)
        preview=request('preview',{'x':0.,'y':1.});assert preview.get('ok'),preview
        started=request('start',{'plan_id':preview['plan_id']});assert started.get('ok'),started
        key={'run_id':started['run_id'],'lease':started['lease']};seq=0;begin=time.monotonic();saw_wait=False
        while time.monotonic()-begin<12:
            seq+=1;request('heartbeat',{**key,'seq':seq});status=request('status')
            if robot.y>.08:robot.drop_pose=True
            if status.get('state')=='waiting_transform':saw_wait=True
            if status.get('state')=='error':break
            time.sleep(.1)
        assert robot.drop_pose and saw_wait,status
        assert status.get('state')=='error' and '位置情報' in status.get('message',''),status
        assert abs(robot.cmd.linear.x)<1e-6 and abs(robot.cmd.angular.z)<1e-6,'Output not zero'
        print('PASS domain92: live TF and scan cannot hide missing processed SLAM poses; wait then stop with zero output')
    finally:
        child.terminate();child.wait(timeout=6);rclpy.shutdown();thread.join(timeout=3);robot.destroy_node()


if __name__=='__main__':main()
