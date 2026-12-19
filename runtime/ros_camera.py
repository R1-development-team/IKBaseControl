"""頭部 RealSense の RGB・depth・CameraInfo を同じタイムスタンプでそろえ、tf と一緒に渡す。

rclpy を別スレッドで回す。トピック名とフレーム名は config/sequence.yaml の camera と tf で変える。
"""
from collections import namedtuple
from threading import Condition, Thread

import numpy as np
from scipy.spatial.transform import Rotation

Frame = namedtuple("Frame", "stamp_ns frame_id rgb depth K")


def image_array(msg, depth):
    h, w = msg.height, msg.width
    if depth:
        if msg.encoding not in ("16UC1", "mono16"):
            raise ValueError("depth の encoding が 16UC1 ではない: %s" % msg.encoding)
        a = np.ndarray((h, w), dtype=">u2" if msg.is_bigendian else "<u2",
                       buffer=memoryview(msg.data), strides=(msg.step, 2))
        return a.astype(np.uint16, copy=True)
    if msg.encoding not in ("rgb8", "bgr8"):
        raise ValueError("RGB の encoding が rgb8/bgr8 ではない: %s" % msg.encoding)
    a = np.ndarray((h, w, 3), dtype=np.uint8, buffer=memoryview(msg.data), strides=(msg.step, 3, 1))
    return (a[:, :, ::-1] if msg.encoding == "bgr8" else a).copy()


def matrix(transform):
    t, q = transform.translation, transform.rotation
    T = np.eye(4)
    T[:3, :3] = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix()
    T[:3, 3] = t.x, t.y, t.z
    return T


class HeadCamera:
    def __init__(self, camera_cfg, tf_cfg):
        import rclpy
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.qos import qos_profile_sensor_data
        from message_filters import Subscriber, TimeSynchronizer
        from sensor_msgs.msg import CameraInfo, Image
        import tf2_ros

        if not rclpy.ok():
            rclpy.init(args=[])
        self.tf_cfg = tf_cfg
        self.node = rclpy.create_node("ikbase_head_camera")
        self.tf = tf2_ros.Buffer()
        self._listener = tf2_ros.TransformListener(self.tf, self.node)
        subs = [Subscriber(self.node, Image, camera_cfg["rgb_topic"], qos_profile=qos_profile_sensor_data),
                Subscriber(self.node, Image, camera_cfg["depth_topic"], qos_profile=qos_profile_sensor_data),
                Subscriber(self.node, CameraInfo, camera_cfg["info_topic"], qos_profile=qos_profile_sensor_data)]
        self._sync = TimeSynchronizer(subs, 10)
        self._sync.registerCallback(self._receive)
        self._cv, self._frame, self._returned = Condition(), None, None
        self.error = None
        self._executor = SingleThreadedExecutor()
        self._executor.add_node(self.node)
        Thread(target=self._executor.spin, daemon=True).start()

    def _receive(self, rgb, depth, info):
        try:
            stamp = rgb.header.stamp.sec * 1_000_000_000 + rgb.header.stamp.nanosec
            frame = Frame(stamp, rgb.header.frame_id, image_array(rgb, False), image_array(depth, True),
                          np.array(info.k, float).reshape(3, 3))
            with self._cv:
                self._frame = frame
                self._cv.notify_all()
        except Exception as exc:
            self.error = str(exc)

    def next(self, timeout=1.0):
        """前回より新しいフレームを待って返す。"""
        with self._cv:
            ok = self._cv.wait_for(lambda: self._frame is not None and self._frame is not self._returned, timeout)
            if not ok:
                raise RuntimeError(self.error or "カメラの画像が届かない（camera の topic を確認）")
            self._returned = self._frame
            return self._frame

    def lookup(self, target, source, stamp_ns, timeout=0.2):
        from rclpy.duration import Duration
        from rclpy.time import Time
        msg = self.tf.lookup_transform(target, source, Time(nanoseconds=stamp_ns),
                                       timeout=Duration(nanoseconds=int(timeout * 1e9)))
        return matrix(msg.transform)

    def frames(self):
        return self.tf.all_frames_as_string()

    def close(self):
        self._executor.shutdown()
        self.node.destroy_node()
