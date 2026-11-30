"""Domain92: preview 25m beyond the source map without creating a motion publisher."""
import os,subprocess,threading,time
from pathlib import Path
from test_pin_navigation_ros import SyntheticRobot,request,wait_for,rclpy


def main():
    rclpy.init();robot=SyntheticRobot();raw_scan=robot.scan_pub
    class WideScan:
        def publish(self,msg):
            msg.range_max=40.;msg.ranges=[30.]*len(msg.ranges);raw_scan.publish(msg)
    robot.scan_pub=WideScan()
    thread=threading.Thread(target=rclpy.spin,args=(robot,),daemon=True);thread.start()
    child=subprocess.Popen(['python3',str(Path(__file__).with_name('pin_navigation.py')),'--port','8768'],env=os.environ.copy())
    try:
        wait_for(lambda:request('status').get('guard_fresh'));time.sleep(1)
        before=robot.total_commands
        preview=request('preview',{'x':25.,'y':0.})
        assert preview.get('ok'),preview
        assert preview['path'][-1]==[25.,0.],preview
        assert len(preview['path'])==2,preview
        rejected=request('preview',{'x':25.0001,'y':0.})
        assert not rejected.get('ok') and '25m' in rejected.get('error',''),rejected
        time.sleep(.3)
        assert robot.total_commands==before and robot.count_publishers('/cmd_vel')==0
        print('PASS domain92: 25m preview extends unknown beyond source map; >25m rejected; no motion publisher or velocity commands')
    finally:
        child.terminate();child.wait(timeout=6);rclpy.shutdown();thread.join(timeout=3);robot.destroy_node()


if __name__=='__main__':main()
