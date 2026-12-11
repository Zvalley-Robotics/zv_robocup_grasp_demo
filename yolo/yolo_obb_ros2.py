"""为比赛抓取提供触发式物品位姿检测和持续的人手 TF。

相机发布已对齐的彩色、深度压缩图和 CameraInfo。物品位姿以彩色光学系
通过 /yolo_obb/object/result 返回。人手 TF 持续发布到 /hand_tf/tf，
供控制器检查抓取区域。
"""

import argparse
import json
import os
import signal
import threading
import time
from collections import deque
from pathlib import Path

import cv2
import numpy as np
import rclpy
from builtin_interfaces.msg import Time
from geometry_msgs.msg import TransformStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, CompressedImage
from std_msgs.msg import Bool, String
from tf2_msgs.msg import TFMessage
from ultralytics import YOLO

TRIGGER_TOPIC = "/yolo_obb/object/detect"
DETECTION_TOPIC = "/yolo_obb/object/result"
TF_TOPIC = "/hand_tf/tf"

# 上游 RealSense 的话题命名空间 (与发布端 multi_realsense_pub.py 的相机名一致)
CAMERA_NS = "/media/camera/head"

DEPTH_SCALE_MM = 1000.0               # 16UC1 深度单位为毫米
DEPTH_SENTINEL_MM = 65535.0           # uint16 通道的哨兵/溢出值, 与空洞一样视为无效
PNG_MAGIC = b"\x89PNG"                # compressedDepth 私有头之后的 PNG 签名
COLOR_STALE_SEC = 2.0                 # 超过此时长没收到彩色帧即视为上游停更
COLOR_HISTORY = 16                    # 缓存最近几帧彩色, 配对不上时向旧帧回退 (~0.8s)
DEPTH_HISTORY = 16                    # 缓存最近几帧深度, 用于按时间戳配对 (~1.8s)


def parse_args():
    parser = argparse.ArgumentParser(description="比赛抓取的 ROS 2 视觉节点")
    weights = Path(__file__).resolve().parent / "weights"
    parser.add_argument("--model", type=Path, default=weights / "best_object.pt",
                        help="物品 OBB 模型权重")
    parser.add_argument("--hand-model", type=Path, default=weights / "best_hand.pt",
                        help="人手检测模型权重")
    parser.add_argument("--in-color",
                        default=os.environ.get("YOLO_IN_COLOR") or f"{CAMERA_NS}/color/image_raw/compressed",
                        help="彩色压缩图话题")
    parser.add_argument("--in-depth",
                        default=f"{CAMERA_NS}/aligned_depth_to_color/image_raw/compressedDepth",
                        help="对齐深度压缩图话题")
    parser.add_argument("--in-info", default=f"{CAMERA_NS}/color/camera_info",
                        help="彩色相机内参话题")
    parser.add_argument("--imgsz", type=int, default=640, help="推理输入尺寸")
    parser.add_argument("--conf", type=float, default=0.3, help="物品检测置信度阈值")
    parser.add_argument("--hand-conf", type=float, default=0.3, help="人手检测置信度阈值")
    parser.add_argument("--rate", type=float, default=10.0, help="人手检测频率（Hz）")
    parser.add_argument("--frame-id", default="camera_real_link", help="彩色相机光学坐标系")
    parser.add_argument("--sync-tolerance", type=float, default=0.25,
                        help="彩色和深度帧配对的最大时间差（秒）")
    args = parser.parse_args()
    if not np.isfinite(args.rate) or args.rate <= 0:
        parser.error("--rate 必须大于 0")
    for path in (args.model, args.hand_model):
        if not path.is_file():
            parser.error(f"缺少模型权重：{path}")
    return args


def from_compressed_bgr(msg):
    """CompressedImage (jpeg/png) -> 可写 BGR numpy 数组。

    imdecode 的第二个参数用 IMREAD_COLOR: 无论源格式声明 bgr8 还是 rgb8,
    OpenCV 一律按三通道 BGR 交回来, 与 OBB 推理输入一致。
    """
    buf = np.frombuffer(msg.data, np.uint8)
    img = cv2.imdecode(buf, cv2.IMREAD_COLOR) if buf.size else None
    if img is None:
        raise ValueError(f"彩色压缩图解码失败: format={msg.format!r}, {buf.size} 字节")
    return img


def from_compressed_depth_mm(msg):
    """compressedDepth -> uint16 毫米数组。

    compressed_depth_image_transport 的 png16 插件在 PNG 前塞了 12 字节私有头,
    必须跳到 PNG 魔数再解 (整包直接 imdecode 会得到 None); 16UC1 对齐深度的
    PNG 本身就是 16 位单通道, 解出来即毫米。
    """
    buf = np.frombuffer(msg.data, np.uint8)
    off = buf.tobytes().find(PNG_MAGIC)
    img = cv2.imdecode(buf[off:], cv2.IMREAD_UNCHANGED) if off >= 0 else None
    if img is None or img.ndim != 2:
        raise ValueError(f"深度压缩图解码失败: format={msg.format!r}, {buf.size} 字节, "
                         f"PNG 头偏移={off}")
    return img


def stamp_sec(stamp):
    """ROS Time -> 秒 (float)。"""
    return float(stamp.sec) + float(stamp.nanosec) * 1e-9


def parse_intrinsics(msg):
    """CameraInfo.K -> 针孔内参 dict; K 非法时返回 None。"""
    k = list(msg.k)
    if len(k) < 9 or k[0] <= 0.0 or k[4] <= 0.0:
        return None
    return {"fx": float(k[0]), "fy": float(k[4]),
            "cx": float(k[2]), "cy": float(k[5])}


def deproject(intr, u, v, depth_m):
    """像素 + 深度 -> 彩色光学坐标系 (x 右, y 下, z 前, 单位米)。"""
    return ((u - intr["cx"]) * depth_m / intr["fx"],
            (v - intr["cy"]) * depth_m / intr["fy"],
            depth_m)


def median_depth(depth_mm, u, v, radius=3):
    """取 (u, v) 邻域内有效深度中值 (米), 空洞/越界时返回 0。"""
    h, w = depth_mm.shape
    if not (0 <= u < w and 0 <= v < h):
        return 0.0
    patch = depth_mm[max(0, v - radius):v + radius + 1,
                     max(0, u - radius):u + radius + 1].astype(np.float32)
    patch = patch[(patch > 0.0) & (patch < DEPTH_SENTINEL_MM)]
    if patch.size == 0:
        return 0.0
    return float(np.median(patch)) / DEPTH_SCALE_MM


class DetectionNode(Node):
    """订阅 RGBD 图像，发布物品位姿 JSON 和人手动态 TF。"""

    def __init__(self, args):
        super().__init__("yolo_obb_ros2")
        self.frame_id = args.frame_id
        self.color_topic = args.in_color
        self.depth_topic = args.in_depth
        self.info_topic = args.in_info
        self.sync_tolerance = args.sync_tolerance

        self._colors = deque(maxlen=COLOR_HISTORY)    # [(帧戳, 收帧单调钟, BGR)]
        self._depths = deque(maxlen=DEPTH_HISTORY)    # [(帧戳, 深度 mm 数组)]
        self._intr = None
        self._pending = False
        self._warned = set()

        self.detection_pub = self.create_publisher(String, DETECTION_TOPIC, 10)
        self.tf_pub = self.create_publisher(TFMessage, TF_TOPIC, 10)
        self.trigger_sub = self.create_subscription(
            Bool, TRIGGER_TOPIC, self._on_trigger, 10)
        # 使用传感器 QoS，以兼容相机发布端的 best effort 话题。
        self.sub_color = self.create_subscription(
            CompressedImage, self.color_topic, self._on_color, qos_profile_sensor_data)
        self.sub_depth = self.create_subscription(
            CompressedImage, self.depth_topic, self._on_depth, qos_profile_sensor_data)
        self.sub_info = self.create_subscription(
            CameraInfo, self.info_topic, self._on_info, qos_profile_sensor_data)

        self.get_logger().info(
            f"持续跟踪人手 {args.rate:g} Hz 发布 {TF_TOPIC}，触发 {TRIGGER_TOPIC} 时发布 "
            f"{DETECTION_TOPIC} (frame_id={self.frame_id})")
        self.get_logger().info(
            f"图像输入: {self.color_topic} + {self.depth_topic} + {self.info_topic}")

    def _warn_once(self, key, text):
        """同类错误只提示一次, 避免高频回调刷屏。"""
        if key not in self._warned:
            self._warned.add(key)
            self.get_logger().warn(text)

    # ------------------------------------------------------------ 上游回调

    def _on_color(self, msg):
        try:
            frame = from_compressed_bgr(msg)
        except Exception as exc:                      # 解码失败等情况只提示一次
            self._warn_once(f"color:{msg.format}", str(exc))
            return
        self._colors.append((stamp_sec(msg.header.stamp), time.monotonic(), frame))

    def _on_depth(self, msg):
        try:
            depth_mm = from_compressed_depth_mm(msg)
        except Exception as exc:
            self._warn_once(f"depth:{msg.format}", str(exc))
            return
        self._depths.append((stamp_sec(msg.header.stamp), depth_mm))

    def _on_info(self, msg):
        intr = parse_intrinsics(msg)
        if intr is None:
            self._warn_once("info", "上游 CameraInfo 的 K 矩阵非法, 无法反投影")
            return
        self._intr = intr

    # ------------------------------------------------------------ 触发指令

    def _on_trigger(self, msg):
        if not msg.data:
            return
        if not self._pending:
            self.get_logger().info("收到检测指令")
        self._pending = True

    def take_trigger(self):
        """取一次待处理触发, 期间多次触发合并为一次。"""
        pending, self._pending = self._pending, False
        return pending

    # ------------------------------------------------------------ 取帧与配对

    def latest_frames(self):
        """配一帧彩色与同一时刻的深度帧。

        彩色与深度到达本机的节奏并不一致 (彩色成批到达且有 60~110ms 延迟, 深度
        几乎无延迟), 只拿最新彩色帧时常与缓存里的所有深度帧都错开。这里保留最近
        数帧彩色, 从新到旧找第一帧能在容差内配上深度的: 既优先用最新画面, 又不会
        因为最新那一帧恰好配不上就整体跳过。

        返回 ((BGR, 深度mm, 内参, 时间差秒, 彩色帧戳秒), None) 或 (None, 不可用原因)。
        人手线程也会调用本方法, 先对 deque 做快照, 避免与回调线程的追加并发迭代。
        """
        colors = list(self._colors)
        depths = list(self._depths)
        if not colors:
            return None, f"未收到彩色帧, 检查上游话题 {self.color_topic}"
        if time.monotonic() - colors[-1][1] > COLOR_STALE_SEC:
            return None, f"上游彩色帧停更超过 {COLOR_STALE_SEC:.0f}s"
        if self._intr is None:
            return None, f"未收到合法内参, 检查上游话题 {self.info_topic}"
        if not depths:
            return None, f"未收到深度帧, 检查上游话题 {self.depth_topic}"

        best_drift = None
        for color_stamp, _recv, frame in reversed(colors):
            stamp, depth_mm = min(depths, key=lambda d: abs(d[0] - color_stamp))
            drift = abs(stamp - color_stamp)
            if best_drift is None or drift < best_drift:
                best_drift = drift
            if drift <= self.sync_tolerance:
                return (frame, depth_mm, self._intr, drift, color_stamp), None
        return None, (f"最近 {len(colors)} 帧彩色里最小的彩色/深度时间差 "
                      f"{best_drift * 1e3:.0f}ms 仍超出容差 "
                      f"{self.sync_tolerance * 1e3:.0f}ms")

    def publish_objects(self, result, depth_mm, intr):
        """把深度有效的 OBB 中心与长边朝向转换为物品位姿。"""
        obb = result.obb
        if obb is None or not len(obb):
            return 0

        corners = obb.xyxyxyxy.cpu().numpy()
        boxes = obb.xywhr.cpu().numpy()
        classes = obb.cls.cpu().numpy().astype(int)
        candidates = []
        for quad, box, class_id in zip(corners, boxes, classes):
            u = float(quad[:, 0].mean())
            v = float(quad[:, 1].mean())
            depth_m = median_depth(depth_mm, int(round(u)), int(round(v)))
            if depth_m <= 0.0:
                continue
            _, _, width, height, theta = box
            yaw = float(theta if width >= height else theta + np.pi / 2.0)
            position = deproject(intr, u, v, depth_m)
            orientation = (0.0, 0.0, float(np.sin(yaw / 2.0)), float(np.cos(yaw / 2.0)))
            candidates.append((result.names[int(class_id)], position, orientation))

        if not candidates:
            return 0

        candidates.sort(key=lambda candidate: (candidate[0], candidate[1][0]))
        seen = {}
        entries = []
        for name, position, orientation in candidates:
            seen[name] = seen.get(name, 0) + 1
            child = name if seen[name] == 1 else f"{name}_{seen[name]}"
            entries.append({
                "frame_id": self.frame_id,
                "child_frame_id": child,
                "name": name,
                "position": list(position),
                "orientation": list(orientation),
            })
        self.detection_pub.publish(String(data=json.dumps(entries)))
        return len(entries)


def _terminate(signum, _frame):
    """SIGTERM/SIGINT -> SystemExit, 让 finally 里的 ROS 资源得以释放。"""
    raise SystemExit(0)


def publish_hand_pose(node, result, depth_mm, intr, stamp):
    """人手检测框 -> 动态 TF (hand, hand_2, ...), 只发 TF 不发 JSON。

    深度取框中心邻域中值, 编号规则与物品一致: 按 x 从左到右排序加序号。
    人手无朝向信息, 旋转用单位四元数。
    返回 (已发布 [(子坐标系名, 位置)], 深度无效数)。
    """
    if result.boxes is None or not len(result.boxes):
        return [], 0

    xyxy = result.boxes.xyxy.cpu().numpy()
    candidates = []
    skipped = 0
    for x1, y1, x2, y2 in xyxy:
        u = float((x1 + x2) / 2.0)
        v = float((y1 + y2) / 2.0)
        depth_m = median_depth(depth_mm, int(round(u)), int(round(v)))
        if depth_m <= 0.0:
            skipped += 1
            continue
        candidates.append(deproject(intr, u, v, depth_m))

    if not candidates:
        return [], skipped

    candidates.sort(key=lambda p: p[0])
    tf_stamp = Time(sec=int(stamp), nanosec=int(round((stamp - int(stamp)) * 1e9)))
    transforms = []
    published = []
    for i, pos_xyz in enumerate(candidates, start=1):
        child = "hand" if i == 1 else f"hand_{i}"
        tf = TransformStamped()
        tf.header.stamp = tf_stamp
        tf.header.frame_id = node.frame_id
        tf.child_frame_id = child
        tf.transform.translation.x, tf.transform.translation.y, \
            tf.transform.translation.z = pos_xyz
        tf.transform.rotation.w = 1.0
        transforms.append(tf)
        published.append((child, pos_xyz))

    node.tf_pub.publish(TFMessage(transforms=transforms))
    return published, skipped


def hand_worker(node, model, args, stop_event):
    """按 --rate 持续检测并发布人手动态 TF。"""
    period = 1.0 / args.rate
    last_log = 0.0
    while not stop_event.is_set():
        cycle_start = time.monotonic()
        frames, _reason = node.latest_frames()
        if frames is not None:
            frame_bgr, depth_mm, intr, _drift, stamp = frames
            results = model.predict(frame_bgr, imgsz=args.imgsz,
                                    conf=args.hand_conf, verbose=False)
            published, skipped = publish_hand_pose(
                node, results[0], depth_mm, intr, stamp)
            if cycle_start - last_log >= 5.0:
                last_log = cycle_start
                if published:
                    poses = "  ".join(
                        f"{child}({p[0]:.3f},{p[1]:.3f},{p[2]:.3f})"
                        for child, p in published)
                    node.get_logger().info(
                        f"[hand] 深度有效 {len(published)}, 跳过 {skipped}, "
                        f"已发布: {poses} -> {TF_TOPIC}")
                else:
                    node.get_logger().info(
                        f"[hand] 未检测到人手或深度全无效 (跳过 {skipped})")
        stop_event.wait(max(0.0, period - (time.monotonic() - cycle_start)))


def main():
    args = parse_args()
    warmup = np.zeros((640, 640, 3), dtype=np.uint8)
    print(f"[YOLO] 加载并预热模型：{args.model}、{args.hand_model}", flush=True)
    object_model = YOLO(args.model)
    object_model.predict(warmup, imgsz=args.imgsz, conf=args.conf, verbose=False)
    hand_model = YOLO(args.hand_model)
    hand_model.predict(warmup, imgsz=args.imgsz, conf=args.hand_conf, verbose=False)

    rclpy.init()
    signal.signal(signal.SIGTERM, _terminate)
    signal.signal(signal.SIGINT, _terminate)
    node = DetectionNode(args)
    hand_stop = threading.Event()
    hand_thread = threading.Thread(
        target=hand_worker, args=(node, hand_model, args, hand_stop),
        name="hand-detect", daemon=True,
    )
    hand_thread.start()
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.05)
            if not node.take_trigger():
                continue
            frames, reason = node.latest_frames()
            if frames is None:
                node.get_logger().warn(f"检测跳过：{reason}")
                continue
            frame_bgr, depth_mm, intr, drift, _stamp = frames
            results = object_model.predict(frame_bgr, imgsz=args.imgsz, conf=args.conf, verbose=False)
            count = node.publish_objects(results[0], depth_mm, intr)
            node.get_logger().info(f"有效物品位姿 {count} 个，彩色/深度时差 {drift * 1e3:.0f} ms")
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        hand_stop.set()
        hand_thread.join(timeout=3.0)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
