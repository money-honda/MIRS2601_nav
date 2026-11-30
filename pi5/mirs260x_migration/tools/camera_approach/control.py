"""Explicit preview/start/stop services. Viewing or selecting a face never starts motors."""
import argparse
import json
import time
import rclpy
from std_srvs.srv import Trigger
from std_msgs.msg import String


def main():
    parser=argparse.ArgumentParser();parser.add_argument('action',choices=['preview','start','stop','status'])
    args=parser.parse_args();rclpy.init();node=rclpy.create_node('camera_approach_control')
    try:
        if args.action=='status':
            latest=[]
            node.create_subscription(String,'/camera_approach/status',lambda m:latest.append(json.loads(m.data)),1)
            deadline=time.monotonic()+3
            while not latest and time.monotonic()<deadline:rclpy.spin_once(node,timeout_sec=.1)
            if not latest:raise RuntimeError('Approach service is not running')
            print(json.dumps(latest[-1],ensure_ascii=False,indent=2));return
        name=args.action
        client=node.create_client(Trigger,'/camera_approach/'+name)
        if not client.wait_for_service(timeout_sec=3):raise RuntimeError('Approach service is not running')
        future=client.call_async(Trigger.Request());rclpy.spin_until_future_complete(node,future,timeout_sec=3)
        if not future.done():raise RuntimeError('Service did not reply; check status/stop')
        result=future.result();print(json.dumps(dict(success=result.success,message=result.message),ensure_ascii=False))
        if not result.success:raise SystemExit(1)
    finally:
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()

if __name__=='__main__':main()
