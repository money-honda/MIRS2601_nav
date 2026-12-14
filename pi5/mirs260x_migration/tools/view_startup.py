"""Prepare an idle sensing stack before display; never request robot motion."""
import json,subprocess,sys,time


def require_quiet_boot():
    """A missing guard can be started only with no other velocity publishers."""
    import rclpy
    rclpy.init();node=rclpy.create_node('view_boot_command_check')
    begin=time.monotonic()
    try:
        while time.monotonic()-begin<4:
            rclpy.spin_once(node,timeout_sec=.05)
            if node.count_publishers('/cmd_vel') or node.count_publishers('/cmd_vel_safe'):
                raise RuntimeError('別の走行指令があるため表示の起動処理を中止しました。先に停止してください')
    finally:node.destroy_node();rclpy.shutdown()


def wait_usb(port,timeout=20):
    deadline=time.monotonic()+timeout
    while not port.exists():
        if time.monotonic()>=deadline:
            raise RuntimeError('LiDARのUSBが認識されていません。USBと補助電源を確認してください')
        time.sleep(.5)


def prepare_view(root,start,processes,port):
    from live_view_recovery import require_idle,recover_view
    from remote_sensing import REMOTE
    needed={'guard':'front_obstacle_stop.py','agent':'micro_ros_agent','nav':'pin_navigation.py'}
    from encoder_runtime import USE_ENCODERS
    if REMOTE and USE_ENCODERS:needed['odom']='odometry_publisher'  # LiDAR and SLAM run on the Jetson
    if not REMOTE:needed.update(lidar='sllidar_node',map='async_slam_toolbox_node')
    state={kind:processes(name) for kind,name in needed.items()}
    if any(len(ids)>1 for ids in state.values()):
        raise RuntimeError('同じ機能の処理が重複しています。make statusを確認してください')
    if not REMOTE:wait_usb(port)
    missing=[kind for kind in needed if not state[kind]]
    if missing:
        if not state['guard']:
            require_quiet_boot();start('guard')
        # An existing moving robot is never reconfigured for a display request.
        require_idle(root)
        print('表示に必要な処理を起動します: '+', '.join(missing),flush=True)
        for kind in ('agent','odom','lidar','map','nav'):
            if kind in missing:start(kind)
    result=recover_view(root,start,processes,port)
    result['boot_started']=missing
    print('起動と点群・地図の準備を確認しました。',flush=True)
    return result


def run_view_session(root,attempts=3):
    """Keep the forwarding channel even if initial preparation needs a retry.

    The child takes/releases the normal command lock per attempt. The session
    itself holds no lock and exits on SSH stdin EOF instead of leaking sleep.
    """
    ready=False
    for attempt in range(attempts):
        try:
            result=subprocess.run(['bash','tools/mirs-command.sh','prepare-view'],cwd=root,
                                  stdin=subprocess.DEVNULL,timeout=120)
            if result.returncode==0:ready=True;break
        except subprocess.TimeoutExpired:
            print('点群の準備が時間内に終わりませんでした。',flush=True)
        if attempt+1<attempts:
            print('起動の準備を待って再確認します。',flush=True);time.sleep(5)
    if not ready:
        print('点群の準備は未完了です。上の理由を確認してください。表示用接続は保持します。',flush=True)
    print('表示用接続を保持しています。このターミナルは開いたままにしてください。',flush=True)
    try:
        while sys.stdin.buffer.read(1):pass
    except KeyboardInterrupt:pass
