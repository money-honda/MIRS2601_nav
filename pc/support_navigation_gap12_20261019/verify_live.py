"""Compare motion checks on the same fresh real scan, without motion output."""
import importlib.util
import json
import math
from pathlib import Path
import sys
import time

HERE=Path(__file__).resolve().parent
sys.path.insert(0,str(HERE.parent))
import rclpy
from pin_navigation import PinNavigation

spec=importlib.util.spec_from_file_location('candidate_scan_safety',HERE/'live_scan_safety.py')
candidate=importlib.util.module_from_spec(spec);spec.loader.exec_module(candidate)

rclpy.init(args=['--ros-args','-r','__node:=post_gap_comparison_readonly'])
n=PinNavigation();observations=[];errors={};last=None;until=time.monotonic()+18
try:
    while time.monotonic()<until and len(observations)<25:
        rclpy.spin_once(n,timeout_sec=.025)
        if n.guard is None or n.map is None or n.scan is None:continue
        try:
            pose=n.ready()
            if n.live_stamp==last:continue
            last=n.live_stamp;old=n.live
            new=candidate.LiveScan(old.ranges,old.amin,old.inc,old.minimum,old.maximum,old.laser)
            support={};c,s=math.cos(pose['a']),math.sin(pose['a'])
            def known_free(x,y):
                value=bool(n.grid.observed_free((pose['x']+c*x-s*y,pose['y']+s*x+c*y)))
                support[(round(x,8),round(y,8))]=value
                return value
            before=old.allows(.1,0.,known_free=known_free)
            after=new.allows(.1,0.,known_free=known_free)
            observations.append({'stamp':last,'before':before,'after':after})
            if not before[0] and after[0]:
                observations[-1].update(ranges=[q if math.isfinite(q) else None for q in old.ranges],
                    amin=old.amin,increment=old.inc,minimum=old.minimum,maximum=old.maximum,
                    laser=old.laser,pose=pose,support=[[x,y,v] for (x,y),v in support.items()])
        except Exception as error:errors[str(error)]=errors.get(str(error),0)+1
    result={'observations':observations,'errors':errors,
            'raw_cmd_publishers':n.count_publishers('/cmd_vel'),
            'before_allowed':sum(row['before'][0] for row in observations),
            'after_allowed':sum(row['after'][0] for row in observations),
            'changed_to_allowed':sum(not row['before'][0] and row['after'][0] for row in observations),
            'changed_to_blocked':sum(row['before'][0] and not row['after'][0] for row in observations)}
    path=HERE.parents[1]/'logs/post-gap12-recorded-comparison-20261019.json'
    path.write_text(json.dumps(result,ensure_ascii=False,indent=2))
    print(json.dumps({**{k:v for k,v in result.items() if k!='observations'},'samples':len(observations)},ensure_ascii=False))
finally:
    n.destroy_node();rclpy.shutdown()
