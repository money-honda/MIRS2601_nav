"""Separate test controller: body acquisition then existing LiDAR tracking."""
import argparse,json,math,sys,time
from pathlib import Path
ROOT=Path('/home/mirs2601/mirs260x_migration')
sys.path[:0]=[str(ROOT/'tools/camera_approach'),str(ROOT/'tools')]
import camera_lidar_navigation as base
from body_target import target_from_status

class BodyApproach(base.CameraLidarApproach):
    def __init__(self,config,settings=None,enable_motion=False,obstacle_stop=True):
        # Only this standalone test process changes its imported module value.
        # No shared file, guard process, or normal-navigation setting is changed.
        base.OBSTACLE_STOP_ENABLED=bool(obstacle_stop)
        super().__init__(config,settings,enable_motion)

    def start(self,request,response):
        # Service discovery/dispatch can outlast the cached range freshness.
        # Refresh from the current verified scan, never extend the age limit.
        if (self.enable_motion and self.armed and self.state=='preview'
                and self.publisher is None and self.one_look is not None):
            try:self.control_one_look()
            except Exception as error:
                self.finish('error',str(error));response.success=False;response.message=str(error)
                return response
        return super().start(request,response)

    def on_target(self,message):
        try:
            if len(message.data)>65536:raise ValueError('Oversized camera metadata')
            status=json.loads(message.data)
            if self.one_look is not None:
                if 'body-test:'+str(status.get('session_id'))!=self.one_look.source:
                    raise ValueError('カメラが再接続されたため停止します')
                return  # No face or repeated body confirmation after the initial lock.
            self.target=target_from_status(status,self.clock(),self.config)
            self.body_box=self.target.body_box
        except (ValueError,TypeError,KeyError) as error:
            if self.one_look is not None:self.finish('error',str(error))
            else:self.target=None

    def person(self):
        if self.count_publishers('/body_test/target')!=1:raise ValueError('体検出の配信元を確認できません')
        if self.one_look is None or self.target is None:raise ValueError('体の初回確認待ち')
        self.one_look.context(self.target.source,self.target.person_id)
        return 0.,self.one_look.image_error(self.config)

    def preview(self,request,response):
        try:
            if self.armed or self.publisher is not None:raise ValueError('先にテストを停止してください')
            self.one_look=None
            if self.target is None or not -.1<=self.clock()-self.target.stamp<=.5:
                raise ValueError('新しい体の検出を待っています')
            self.sensors_ready()
            self.lidar_range=self.lidar_stamp=None;self.range_details=None
            distance=self.distance(self.settings.reference_distance_m)
            u=self.target.bbox[0]+self.target.bbox[2]/2
            ray=math.atan2(self.config.cx_px-u,self.config.fx_px)+math.radians(self.config.camera_yaw_deg)
            cx,cy=self.config.camera_x_m,self.config.camera_y_m
            dot=cx*math.cos(ray)+cy*math.sin(ray)
            length=-dot+math.sqrt(dot*dot+distance*distance-cx*cx-cy*cy)
            bearing=math.atan2(cy+length*math.sin(ray),cx+length*math.cos(ray))
            track=base.SurfaceTrack(self.target.source,self.target.person_id,self.lidar_stamp,distance,bearing)
            track.update(self.live.points,self.lidar_stamp,self.clock())
            self.one_look=track;self.visual=None;self.armed=True
            self.acquiring_at=time.monotonic();self.state='measuring'
            self.message='テスト用: 体を検出、LiDARの追跡確認中'
            response.success=True;response.message=self.message
        except Exception as error:response.success=False;response.message=str(error)
        return response

def main():
    parser=argparse.ArgumentParser();parser.add_argument('--enable-motion',action='store_true')
    parser.add_argument('--obstacle-stop',choices=['on','off'],default='on');args=parser.parse_args()
    base.rclpy.init(args=['--ros-args','-r','__node:=body_approach_test',
        '-r','/person_target:=/body_test/target','-r','/camera_approach/status:=/body_test/status',
        *sum((['-r','/camera_approach/'+a+':=/body_test/'+a] for a in ('preview','start','stop','heartbeat')),[])])
    settings=base.ApproachSettings(linear_mps=.1,angular_rps=.4,max_duration_s=None,stop_distance_m=1.)
    node=BodyApproach(base.Configuration.load(ROOT/'tools/camera_approach/config.json'),settings,args.enable_motion,args.obstacle_stop=='on')
    try:base.rclpy.spin(node)
    except (KeyboardInterrupt,base.ExternalShutdownException):pass
    finally:
        if base.rclpy.ok():node.zero()
        node.destroy_node()
        if base.rclpy.ok():base.rclpy.shutdown()

if __name__=='__main__':main()
