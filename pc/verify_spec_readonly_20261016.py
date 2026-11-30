"""Real sensor checks without HTTP server or any motion publisher."""
import collections,json,sys,time
from types import SimpleNamespace as NS
sys.path.insert(0,'/home/mirs2601/mirs260x_migration/tools')
import numpy as np
import rclpy
from pin_navigation import PinNavigation,TransformPending
from front_obstacle_stop import FrontStop

rclpy.init(args=['--ros-args','-r','__node:=read_only_spec_check'])
node=PinNavigation();start=time.monotonic();last=0.;counts=collections.Counter();travel=collections.Counter();examples={};poses=[]
try:
    while time.monotonic()-start<12:
        rclpy.spin_once(node,timeout_sec=.025)
        if time.monotonic()-start<5 or time.monotonic()-last<.1:continue
        last=time.monotonic()
        try:
            pose=node.ready();counts['ready']+=1
            if node.localized_pose is not None:poses.append(dict(node.localized_pose))
            context=NS(map=node.map,map_at=node.map_at,map_values=np.asarray(node.map.data).reshape(node.map.info.height,node.map.info.width),
                       scan_stamp=node.scan_queue[-1][0].header.stamp,map_pose_key=None,map_pose=None,buffer=node.buffer)
            # Use the exact scan chosen by ready(), not a newer queued scan.
            for scan,received in node.scan_queue:
                if (scan.header.stamp.sec,scan.header.stamp.nanosec)==node.live_stamp:context.scan_stamp=scan.header.stamp;break
            for name,v in [('forward',.10),('reverse',-.10)]:
                nav_ok,reason=node.motion_allowed(v,0.,pose)
                guard_ok,guard_reason=node.live.direction_clear(v,known_free=lambda x,y:FrontStop.known_free(context,x,y))
                travel[name+'_allowed' if nav_ok and guard_ok else name+'_blocked']+=1
                if not nav_ok or not guard_ok:examples[name]=(reason,guard_reason)
        except TransformPending as error:counts['pending']+=1;examples['pending']=str(error)
        except Exception as error:counts[type(error).__name__]+=1;examples[type(error).__name__]=str(error)
    print(json.dumps({'counts':dict(counts),'travel_clearance':dict(travel),'examples':examples,
                      'localized_pose_spread':{key:max(p[key] for p in poses)-min(p[key] for p in poses) for key in ('x','y','a')} if poses else {},
                      'command_publisher_created':node.publisher is not None,'raw_publishers':node.count_publishers('/cmd_vel')},ensure_ascii=False))
finally:node.destroy_node();rclpy.shutdown()

