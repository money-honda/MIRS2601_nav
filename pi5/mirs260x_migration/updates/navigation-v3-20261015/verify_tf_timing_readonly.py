"""Exercise readiness against real data; no command publisher or HTTP server."""
import sys,time,json,collections
sys.path.insert(0,'/home/mirs2601/mirs260x_migration/tools')
import rclpy
from pin_navigation import PinNavigation,TransformPending

rclpy.init(args=['--ros-args','-r','__node:=read_only_nav_timing_check'])
node=PinNavigation();end=time.monotonic()+10;warm=time.monotonic()+2;last=0.;counts=collections.Counter();ages=[];examples={}
try:
    while time.monotonic()<end:
        rclpy.spin_once(node,timeout_sec=.025)
        if time.monotonic()<warm or time.monotonic()-last<.1:continue
        last=time.monotonic()
        try:
            node.ready();counts['ready']+=1
            ns=node.get_clock().now().nanoseconds
            ages.append((ns-node.live_stamp[0]*10**9-node.live_stamp[1])*1e-9)
        except TransformPending as error:counts['pending']+=1;examples['pending']=str(error)
        except Exception as error:counts[type(error).__name__]+=1;examples[type(error).__name__]=str(error)
    print(json.dumps({'counts':dict(counts),'examples':examples,'scan_age_range_s':[min(ages),max(ages)] if ages else None,
                      'command_publisher_created':node.publisher is not None,'raw_publishers':node.count_publishers('/cmd_vel')},ensure_ascii=False))
finally:node.destroy_node();rclpy.shutdown()
