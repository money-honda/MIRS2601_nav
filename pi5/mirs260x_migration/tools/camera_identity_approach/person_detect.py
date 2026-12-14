# ROS2 人物検知ノード: 人が画像のどの方向にいるか + 体の向き + (見えれば)顔の向き。
#
# ■ 使い方 (カメラノード usb_cam / v4l2_camera 等が /image_raw を出している前提)
#     python3 person_detect.py --ros-args -p hfov_deg:=62.0 -p max_fps:=5.0
#   ※ float パラメータは小数点付きで渡す (62 ではなく 62.0)。
#   依存: ROS2 (rclpy, geometry_msgs, sensor_msgs) + `pip install mediapipe "numpy<2"`
#   出力: ~/persons (PoseArray: 体), ~/heads (PoseArray: 顔が取れた人のみ), 1秒ごとのINFOログ
#   座標系: 入力画像の frame_id (カメラ光学系: x右, y下, z前)
#     position    = 人物への方向の単位ベクトル (深度は推定しない。深度が分かれば倍すれば3D位置)
#     orientation = 向きのyaw。identity = カメラ正対。回すと前方(0,0,-1)が(sin yaw,0,-cos yaw)になる
#   yaw: 0=カメラ正対, +90=画像の右向き, -90=画像の左向き, ±180=背面
#
# ■ 精度の限界・未検証事項 (ユーザー報告済み)
#  1. 深度は推定しない。位置は方向(bearing/elevation)のみ。
#  2. 方位角はピンホールモデル + 水平画角 hfov_deg(既定70は仮値)で計算。実カメラの画角に
#     合わせないと画像端で数度ずれる。レンズ歪みは補正しない。
#  3. 体の向きは単眼RGB由来の粗い推定(肩+腰のzに依存)。実用できるのは「前面/右/左/背面」の
#     4分類まで。角度値は±20〜30度程度の誤差を見込む(実測検証はしていない)。
#     真横付近は不安定。背面では左右ラベルの取り違えでyawが反転しうる。
#  4. 顔の向きは、鼻と目が見え、頭部ROIが min_face_px(既定60px)以上のときだけ出る。
#     背面・遠方・深い横顔では出ない。顔の向きが出ない人は ~/heads に含まれない。
#  5. 複数人(最大3人)のID追跡はしない。順序は画像左→右のみで、人が交差すると入れ替わる。
#     人が重なると検出が落ちる。
#  6. 全身が映らず腰が使えないと肩だけで推定するため精度が下がる。肩が見えない人は出さない。
#  7. 符号規約(MediaPipeのz軸/顔変換行列の向き)は実機での確認が必要。右を向いてyaw>0に
#     ならなければ -p body_yaw_sign:=-1 / head_yaw_sign:=-1 で反転する。正面を向いて顔のyawが
#     ±180付近なら行列の向き規約が想定と異なるのでコード修正が必要。
#  8. ROS2側(購読/発行/QoS)は開発PC(Windows, ROSなし)では未検証。純粋関数のみ
#     test_person_detect.py で検証済み。実機での検証が必要。
#
# ■ メモリ: 2GB以内が目標。モデルは Pose(lite)+Face の2つのみ、cv2/cv_bridge不使用、
#   QoSはdepth=1で画像が溜まらない。ピークRSSを10秒ごとにログし、2GB超でWARNする(Linuxのみ)。
#   参考実測: Windows開発PCで両モデル読込+640x480処理後 約410MB (Raspberry Piでは未測定)。

import math
import os
import time
import urllib.request

import mediapipe as mp
import numpy as np
from mediapipe.tasks.python import BaseOptions, vision

try:
    import resource  # Linuxのみ。メモリ監視用
except ImportError:
    resource = None

try:
    import rclpy
    from geometry_msgs.msg import Pose, PoseArray
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Image
except ImportError:  # ROSなし環境でも純粋関数をテストできるようにする
    Node = object

MAX_PERSONS = 3
MEM_LIMIT_MB = 2048

# モデル置き場は MIRS2601_mental-detect/config.py と同じ規約 (MIRS_MODEL_DIR > MIRS_DATA_DIR/models)
_DATA_DIR = os.environ.get("MIRS_DATA_DIR") or os.path.join(
    os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "MIRS_data")
MODEL_DIR = os.environ.get("MIRS_MODEL_DIR") or os.path.join(_DATA_DIR, "models")
_URL = "https://storage.googleapis.com/mediapipe-models/"
POSE_URL = _URL + "pose_landmarker/pose_landmarker_lite/float16/latest/pose_landmarker_lite.task"
FACE_URL = _URL + "face_landmarker/face_landmarker/float16/1/face_landmarker.task"

# MediaPipe Pose のランドマーク番号
NOSE, L_EYE, R_EYE, L_EAR, R_EAR, MOUTH_L, MOUTH_R = 0, 2, 5, 7, 8, 9, 10
L_SHOULDER, R_SHOULDER, L_HIP, R_HIP = 11, 12, 23, 24


# ---------------------------------------------------------------- 純粋関数 (ROS非依存)

def ensure_model(url):
    path = os.path.join(MODEL_DIR, url.rsplit("/", 1)[-1])
    if not os.path.exists(path):
        os.makedirs(MODEL_DIR, exist_ok=True)
        urllib.request.urlretrieve(url, path + ".part")
        os.replace(path + ".part", path)  # 中断した半端ファイルを正規扱いしない
    return path


def image_to_rgb(data, h, w, step, encoding):
    """sensor_msgs/Image のフィールド → 連続な RGB uint8 (h, w, 3)。cv_bridge不使用。"""
    c = {"rgb8": 3, "bgr8": 3, "mono8": 1}.get(encoding)
    if c is None:
        raise ValueError(f"未対応のencoding: {encoding} (rgb8/bgr8/mono8のみ)")
    a = np.frombuffer(data, np.uint8).reshape(h, step)[:, : w * c].reshape(h, w, c)
    if encoding == "bgr8":
        a = a[..., ::-1]
    elif c == 1:
        a = np.repeat(a, 3, axis=2)
    return np.ascontiguousarray(a)


def pixel_to_ray(u, v, w, h, hfov_deg):
    """画素 → カメラ光学系(x右, y下, z前)の単位方向ベクトル。ピンホール・歪み無視。"""
    f = (w / 2) / math.tan(math.radians(hfov_deg) / 2)
    r = np.array([(u - w / 2) / f, (v - h / 2) / f, 1.0])
    return r / np.linalg.norm(r)


def ray_angles(ray):
    """方向ベクトル → (bearing[deg] 右が正, elevation[deg] 上が正)。"""
    return (math.degrees(math.atan2(ray[0], ray[2])),
            math.degrees(math.atan2(-ray[1], math.hypot(ray[0], ray[2]))))


def body_yaw(vis, wld, vis_min):
    """肩(+腰)の左右ベクトルから体のyaw[deg]。肩が見えない/縮退していれば None。
    vis: (33,) visibility, wld: (33,3) ワールド座標。左右ベクトル = 左 - 右 (人物の解剖学的左右)。
    f = left × up (up=(0,-1,0)) より前方 = (dz, 0, -dx) → yaw = atan2(dz, dx)。"""
    d = np.zeros(2)
    for i, (l, r) in enumerate(((L_SHOULDER, R_SHOULDER), (L_HIP, R_HIP))):
        if min(vis[l], vis[r]) >= vis_min:
            d += wld[l, [0, 2]] - wld[r, [0, 2]]
        elif i == 0:
            return None
    return None if np.hypot(*d) < 0.1 else math.degrees(math.atan2(d[1], d[0]))


def yaw_label(yaw):
    a = abs(yaw)
    return "front" if a < 45 else "back" if a > 135 else "right" if yaw > 0 else "left"


def yaw_quat(yaw_deg):
    """yaw → クォータニオン (x, y, z, w)。カメラ光学系のy軸(下)まわりに -yaw 回す。"""
    h = math.radians(yaw_deg) / 2
    return 0.0, -math.sin(h), 0.0, math.cos(h)


def square_box(x0, y0, x1, y1, w, h):
    """画像内に収まる正方形の切り出し枠 (x0,y0,x1,y1)。中心は保ち、大きい方の辺を採る。
    MediaPipe の顔検出は IMAGE_DIMENSIONS を渡さないと正方形でないROIの座標がずれるため、必ずこれを通す。"""
    side = int(round(min(max(x1 - x0, y1 - y0), w, h)))
    x0 = int(round(min(max((x0 + x1 - side) / 2, 0), w - side)))
    y0 = int(round(min(max((y0 + y1 - side) / 2, 0), h - side)))
    return x0, y0, x0 + side, y0 + side


def head_roi(vis, uv, w, h, vis_min, min_px):
    """顔が検出できそうなら頭部ROI (x0,y0,x1,y1)[px, 画像内・正方形]、無理なら None。
    鼻と片目以上が見えていること、一辺が min_px 以上であること。"""
    if vis[NOSE] < vis_min or max(vis[L_EYE], vis[R_EYE]) < vis_min:
        return None
    ids = [i for i in (NOSE, L_EYE, R_EYE, L_EAR, R_EAR, MOUTH_L, MOUTH_R) if vis[i] >= vis_min]
    lo, hi = uv[ids].min(0), uv[ids].max(0)
    # 一辺 = 外接の2.2倍。耳が見えず外接が小さい時は両目間隔の5倍を下限にする (経験則)
    side = max(2.2 * (hi - lo).max(), 5.0 * np.linalg.norm(uv[L_EYE] - uv[R_EYE]))
    c = (lo + hi) / 2
    x0, y0, x1, y1 = square_box(c[0] - side / 2, c[1] - side / 2, c[0] + side / 2, c[1] + side / 2, w, h)
    return None if x1 - x0 < min_px else (x0, y0, x1, y1)


def head_yaw(matrix):
    """MediaPipe顔変換行列(OpenGL系, 顔は+Z向き)から光学系基準のyaw[deg]。"""
    return math.degrees(math.atan2(matrix[0][2], matrix[2][2]))


def detect(rgb, pose, face, ts_ms, hfov_deg, vis_min, min_face_px, body_sign=1, head_sign=1):
    """1フレームを解析し、画像左→右順の人物リスト [{ray, yaw, head: None|{ray, yaw}}] を返す。"""
    h, w = rgb.shape[:2]
    res = pose.detect_for_video(mp.Image(image_format=mp.ImageFormat.SRGB, data=rgb), ts_ms)
    out = []
    for norm, world in zip(res.pose_landmarks, res.pose_world_landmarks):
        vis = np.array([p.visibility for p in norm])
        uv = np.array([[p.x * w, p.y * h] for p in norm])
        wld = np.array([[p.x, p.y, p.z] for p in world])
        yaw = body_yaw(vis, wld, vis_min)
        if yaw is None:
            continue
        torso = [i for i in (L_SHOULDER, R_SHOULDER, L_HIP, R_HIP) if vis[i] >= vis_min]
        person = {"ray": pixel_to_ray(*uv[torso].mean(0), w, h, hfov_deg),
                  "yaw": yaw * body_sign, "head": None}
        roi = head_roi(vis, uv, w, h, vis_min, min_face_px)
        if roi:
            x0, y0, x1, y1 = roi
            crop = np.ascontiguousarray(rgb[y0:y1, x0:x1])
            fr = face.detect(mp.Image(image_format=mp.ImageFormat.SRGB, data=crop))
            if fr.facial_transformation_matrixes:
                person["head"] = {
                    "ray": pixel_to_ray((x0 + x1) / 2, (y0 + y1) / 2, w, h, hfov_deg),
                    "yaw": head_yaw(fr.facial_transformation_matrixes[0]) * head_sign}
        out.append(person)
    return sorted(out, key=lambda p: p["ray"][0])


# ---------------------------------------------------------------- ROS2 ノード

def to_pose_array(header, items):
    """items: [(ray, yaw_deg), ...] → PoseArray"""
    pa = PoseArray(header=header)
    for ray, yaw in items:
        p = Pose()
        p.position.x, p.position.y, p.position.z = (float(v) for v in ray)
        p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w = yaw_quat(yaw)
        pa.poses.append(p)
    return pa


class PersonDetect(Node):
    def __init__(self):
        super().__init__("person_detect")
        dp = lambda name, default: self.declare_parameter(name, default).value
        topic = dp("image_topic", "/image_raw")
        self.hfov = dp("hfov_deg", 70.0)  # 要実機調整
        self.vis_min = dp("min_visibility", 0.5)
        self.min_face_px = dp("min_face_px", 60)
        self.body_sign = dp("body_yaw_sign", 1)
        self.head_sign = dp("head_yaw_sign", 1)
        self.min_dt = 1.0 / dp("max_fps", 10.0)
        self.last_t = 0.0
        self.last_ts = 0

        self.pose = vision.PoseLandmarker.create_from_options(vision.PoseLandmarkerOptions(
            base_options=BaseOptions(model_asset_path=ensure_model(POSE_URL)),
            running_mode=vision.RunningMode.VIDEO, num_poses=MAX_PERSONS))
        self.face = vision.FaceLandmarker.create_from_options(vision.FaceLandmarkerOptions(
            base_options=BaseOptions(model_asset_path=ensure_model(FACE_URL)),
            running_mode=vision.RunningMode.IMAGE, num_faces=1,
            output_facial_transformation_matrixes=True))

        self.pub_body = self.create_publisher(PoseArray, "~/persons", 10)
        self.pub_head = self.create_publisher(PoseArray, "~/heads", 10)
        self.create_subscription(Image, topic, self.on_image, qos_profile_sensor_data)
        self.create_timer(10.0, self.check_mem)
        self.get_logger().info(f"subscribe {topic} (hfov={self.hfov}deg)")

    def on_image(self, msg):
        now = time.monotonic()
        if now - self.last_t < self.min_dt:
            return
        self.last_t = now
        rgb = image_to_rgb(msg.data, msg.height, msg.width, msg.step, msg.encoding)
        self.last_ts = max(int(now * 1000), self.last_ts + 1)  # VIDEOモードは単調増加が必須
        people = detect(rgb, self.pose, self.face, self.last_ts, self.hfov, self.vis_min,
                        self.min_face_px, self.body_sign, self.head_sign)

        self.pub_body.publish(to_pose_array(msg.header, [(p["ray"], p["yaw"]) for p in people]))
        self.pub_head.publish(to_pose_array(
            msg.header, [(p["head"]["ray"], p["head"]["yaw"]) for p in people if p["head"]]))

        lines = []
        for i, p in enumerate(people):
            bearing, elev = ray_angles(p["ray"])
            head = f" head_yaw={p['head']['yaw']:+.0f}" if p["head"] else ""
            lines.append(f"[{i}] bearing={bearing:+.1f} elev={elev:+.1f} "
                         f"body={yaw_label(p['yaw'])}({p['yaw']:+.0f}){head}")
        # throttleは呼び出し箇所単位なので、全員分を1回のログにまとめる
        self.get_logger().info("\n".join(lines) or "no person", throttle_duration_sec=1.0)

    def check_mem(self):
        if resource is None:
            return
        mb = resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / 1024  # Linuxの単位はKB
        log = self.get_logger().warning if mb > MEM_LIMIT_MB else self.get_logger().info
        log(f"peak RSS {mb:.0f} MB (limit {MEM_LIMIT_MB})")


def main():
    rclpy.init()
    node = PersonDetect()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.pose.close()  # 閉じないと終了時にMediaPipeの__del__が例外ログを出す
        node.face.close()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
