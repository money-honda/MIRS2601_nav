"""Stationary, read-only alignment capture; never arms or enables navigation."""
import argparse
from dataclasses import replace
import json
from pathlib import Path
import sys
import time
sys.path.insert(0,str(Path(__file__).resolve().parent.parent))
import rclpy
from camera_navigation import CameraApproachNavigation,TransformPending
from person_approach.person_target import Configuration,associate


def main():
    p=argparse.ArgumentParser();p.add_argument('--label',required=True);p.add_argument('--output',type=Path,required=True)
    p.add_argument('--seconds',type=float,default=10);p.add_argument('--config',type=Path,default=Path(__file__).with_name('config.json'))
    args=p.parse_args();config=replace(Configuration.load(args.config),bearing_gate_deg=15.)
    rclpy.init(args=['--ros-args','-r','__node:=camera_alignment_read_only'])
    node=CameraApproachNavigation(config);samples=[];seen=set();errors={};deadline=time.monotonic()+args.seconds
    try:
        while time.monotonic()<deadline:
            rclpy.spin_once(node,timeout_sec=.03)
            try:
                if node.count_publishers('/cmd_vel')!=0:raise ValueError('A motion publisher is active')
                camera=node.camera_target
                if camera is None:raise ValueError('No selected camera target')
                key=(camera.source,camera.stamp)
                if key in seen:continue
                legs,stamp,pose=node.paired_observation()
                point,_=associate(camera,legs,config,(pose['x'],pose['y'],pose['a']))
                if not 1.2<=math.hypot(*point)<=3.2:raise ValueError('Stand between 1.2 and 3.2 metres')
                samples.append(dict(label=args.label,source=camera.source,person_id=camera.person_id,stamp=camera.stamp,
                                    x=point[0],y=point[1],u=camera.bbox[0]+camera.bbox[2]/2,
                                    yaw=camera.yaw,pitch=camera.pitch,pose=[pose['x'],pose['y'],pose['a']]))
                seen.add(key)
            except (ValueError,TransformPending) as error:errors[str(error)]=errors.get(str(error),0)+1
        args.output.write_text(json.dumps(dict(samples=samples,errors=errors),indent=2))
        print(json.dumps(dict(samples=len(samples),errors=errors,physical_motion=False)),flush=True)
    finally:
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()

if __name__=='__main__':
    import math
    main()
