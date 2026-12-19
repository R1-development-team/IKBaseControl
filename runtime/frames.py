"""torso_link ← head_optical と torso_link ← pelvis を、画像の時刻に合わせて取る。

tf.source: tf   ... ROS の tf から取る（既定）
tf.source: urdf ... tf が使えないとき。URDF と rt/lowstate の腰角度から計算する
"""
from controller.g1_kinematics import TorsoFrames


class FrameSource:
    def __init__(self, tf_cfg, camera=None, bridge=None):
        self.cfg, self.camera, self.bridge = tf_cfg, camera, bridge
        self.urdf = TorsoFrames() if tf_cfg["source"] == "urdf" else None

    def at(self, frame):
        """(T_torso_optical, T_torso_pelvis) を返す。"""
        c = self.cfg
        if self.urdf is not None:
            if self.bridge is None:
                raise RuntimeError("tf.source=urdf には rt/lowstate の腰角度が必要")
            return self.urdf.torso_from_optical(), self.urdf.torso_from_pelvis(self.bridge.latest().waist)
        optical = c.get("camera_frame") or frame.frame_id
        return (self.camera.lookup(c["torso_frame"], optical, frame.stamp_ns),
                self.camera.lookup(c["torso_frame"], c["pelvis_frame"], frame.stamp_ns))

    def torso_from_pelvis_now(self):
        """いまの torso ← pelvis（腰を動かす工程で、箱を torso 座標に直すのに使う）。"""
        if self.urdf is not None:
            return self.urdf.torso_from_pelvis(self.bridge.latest().waist)
        return self.camera.lookup(self.cfg["torso_frame"], self.cfg["pelvis_frame"], 0)  # 0 は最新
