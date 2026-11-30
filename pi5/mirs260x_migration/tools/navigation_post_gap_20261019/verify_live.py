"""Compare motion checks on the same fresh real scan, without motion output."""
import importlib.util
import json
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
            before=n.motion_allowed(.1,0.,pose)
            n.live=new
            after=n.motion_allowed(.1,0.,pose)
            n.live=old
            observations.append({'stamp':last,'before':before,'after':after})
        except Exception as error:errors[str(error)]=errors.get(str(error),0)+1
    result={'observations':observations,'errors':errors,
            'raw_cmd_publishers':n.count_publishers('/cmd_vel'),
            'before_allowed':sum(row['before'][0] for row in observations),
            'after_allowed':sum(row['after'][0] for row in observations),
            'changed_to_allowed':sum(not row['before'][0] and row['after'][0] for row in observations),
            'changed_to_blocked':sum(row['before'][0] and not row['after'][0] for row in observations)}
    path=HERE.parents[1]/'logs/post-gap-comparison-20261019.json'
    path.write_text(json.dumps(result,ensure_ascii=False,indent=2))
    print(json.dumps({**{k:v for k,v in result.items() if k!='observations'},'samples':len(observations)},ensure_ascii=False))
finally:
    n.destroy_node();rclpy.shutdown()
