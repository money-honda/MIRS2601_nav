"""Preserve map and lifecycle node; restamp map->odom with a separate SLAM watchdog."""
import datetime,json,math,subprocess,time,urllib.request,shutil
from pathlib import Path
import yaml,rclpy
from std_msgs.msg import Int32MultiArray,Float64MultiArray
from geometry_msgs.msg import PoseWithCovarianceStamped
from lifecycle_msgs.srv import ChangeState,GetState
from rcl_interfaces.srv import SetParameters
from rcl_interfaces.msg import Parameter,ParameterValue,ParameterType
from slam_toolbox.srv import DeserializePoseGraph

ROOT=Path('/home/mirs2601/mirs260x_migration')


def main():
    req=urllib.request.Request('http://127.0.0.1:8767/stop',data=b'{}',headers={'Content-Type':'application/json'})
    with urllib.request.urlopen(req,timeout=3) as response:
        if not json.load(response).get('ok'):raise RuntimeError('Navigation cancellation failed')
    rclpy.init();node=rclpy.create_node('preserve_map_and_fix_tf')
    enc=[];diag=[];poses=[]
    node.create_subscription(Int32MultiArray,'/encoder',lambda m:enc.append(list(m.data)),20)
    node.create_subscription(Float64MultiArray,'/rc_debug',lambda m:diag.append(list(m.data)),20)
    node.create_subscription(PoseWithCovarianceStamped,'/pose',lambda m:poses.append((time.monotonic(),m)),10)
    def call(cls,path,request,timeout=20):
        client=node.create_client(cls,path)
        try:
            if not client.wait_for_service(timeout_sec=5):raise RuntimeError('Missing service '+path)
            future=client.call_async(request);rclpy.spin_until_future_complete(node,future,timeout_sec=timeout)
            if not future.done() or future.exception():raise RuntimeError('Service failed '+path)
            return future.result()
        finally:node.destroy_client(client)
    def state():return call(GetState,'/slam_toolbox/get_state',GetState.Request()).current_state.id
    def transition(value):
        request=ChangeState.Request();request.transition.id=value
        if not call(ChangeState,'/slam_toolbox/change_state',request).success:raise RuntimeError('Lifecycle transition failed '+str(value))
    def restamp(value):
        request=SetParameters.Request();request.parameters=[Parameter(name='restamp_tf',value=ParameterValue(type=ParameterType.PARAMETER_BOOL,bool_value=value))]
        response=call(SetParameters,'/slam_toolbox/set_parameters',request)
        if not response.results or not all(v.successful for v in response.results):raise RuntimeError('TF parameter rejected')
    def restore(base,pose):
        request=DeserializePoseGraph.Request();request.filename=base;request.match_type=2
        request.initial_pose.x=pose[0];request.initial_pose.y=pose[1];request.initial_pose.theta=pose[2]
        call(DeserializePoseGraph,'/slam_toolbox/deserialize_map',request,timeout=45)
    try:
        end=time.monotonic()+5
        while time.monotonic()<end:rclpy.spin_once(node,timeout_sec=.05)
        if node.count_publishers('/cmd_vel')!=0:raise RuntimeError('A motion command is active')
        if len(enc)<10 or len(diag)<10 or not poses:raise RuntimeError('Need fresh encoder, diagnostics and SLAM pose')
        if any(max(v[i] for v in enc[-30:])-min(v[i] for v in enc[-30:])>20 for i in (0,1)):
            raise RuntimeError('Robot is not stationary')
        if any(abs(row[i])>1e-6 for row in diag[-20:] for i in (3,4,6,7,8,9)):
            raise RuntimeError('Nonzero motor diagnostics')
        received,msg=poses[-1]
        if time.monotonic()-received>2.5:raise RuntimeError('SLAM pose is not fresh')
        p=msg.pose.pose;q=p.orientation
        anchor=[p.position.x,p.position.y,math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))]
        if state()!=3:raise RuntimeError('SLAM must start active')
        saved=subprocess.run(['bash',str(ROOT/'tools/mirs-command.sh'),'save'],capture_output=True,text=True,check=True,timeout=60)
        lines=[line.split('Saved map and graph: ',1)[1] for line in saved.stdout.splitlines() if line.startswith('Saved map and graph: ')]
        if len(lines)!=1:raise RuntimeError('Could not identify saved map')
        base=lines[0]
        for extension in ('.posegraph','.data','.yaml','.pgm'):
            path=Path(base+extension)
            if not path.is_file() or not path.stat().st_size:raise RuntimeError('Incomplete saved map '+str(path))
        config=ROOT/'tools/mobile-mapping/params-lidar-pose-20261013.yaml'
        original=yaml.safe_load(config.read_text());old=bool(original['slam_toolbox']['ros__parameters'].get('restamp_tf',False))
        backup=config.with_name(config.name+'.before-restamp-'+datetime.datetime.now().strftime('%Y%m%d-%H%M%S'))
        shutil.copy2(config,backup)
        print(json.dumps({'saved_map':base,'pose':anchor,'config_backup':str(backup)}),flush=True)
        try:
            transition(4);transition(2);restamp(True);transition(1)
            if state()==2:transition(3)
            if state()!=3:raise RuntimeError('SLAM did not activate')
            restored_at=time.monotonic();restore(base,anchor)
            fresh=None;end=time.monotonic()+15
            while time.monotonic()<end:
                rclpy.spin_once(node,timeout_sec=.05)
                if poses and poses[-1][0]>restored_at:
                    fresh=poses[-1][1];break
            if fresh is None:raise RuntimeError('Restored graph has no new localization')
            fp=fresh.pose.pose
            if math.hypot(fp.position.x-anchor[0],fp.position.y-anchor[1])>.4:
                raise RuntimeError('Restored localization moved too far from saved position')
            original['slam_toolbox']['ros__parameters']['restamp_tf']=True
            temporary=config.with_name(config.name+'.tf-update-tmp');temporary.write_text(yaml.safe_dump(original));temporary.replace(config)
            print(json.dumps({'restamp_tf':True,'map_preserved':base,'restored_position':[fp.position.x,fp.position.y],'slam_state':state()}),flush=True)
        except BaseException:
            shutil.copy2(backup,config)
            # Preserve the saved graph even if a lifecycle/restore step fails.
            try:
                if state()==3:transition(4)
                if state()==2:transition(2)
                restamp(old)
                if state()==1:transition(1)
                if state()==2:transition(3)
                restore(base,anchor)
                print('Previous configuration and saved graph restored',flush=True)
            except Exception as rollback:
                print('Saved graph retained; recovery needs attention: '+str(rollback),flush=True)
            raise
    finally:node.destroy_node();rclpy.shutdown()


if __name__=='__main__':main()
