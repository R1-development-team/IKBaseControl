"""runtime/run_label.py --sim: 実機の代わりに sim/ の物体・カメラ・関節で、工程をそのまま動かす。

工程のコード（label_detect、label_take、label_attach）は実機と同じものを通す。実機と違うのは次だけ:
- posture: 箱の検出は待たず、waist.pitch_deg で止める（ダミーの箱と同じ扱い）
- box_detect: 箱の姿勢はシミュレーションの真値を使う（箱の検出器は机の AprilTag を要るため）
- マーカーの補正はしない（右手のマーカーは描かない。FK に誤差がないので E は単位行列）
- 結果は runs/sim_latest/ と runs/sim-<時刻>/（実機の runs/latest/ を上書きしない）
"""
import copy
import time

import numpy as np

from runtime import results


def setup(cfg_raw):
    raw = copy.deepcopy(cfg_raw)
    raw["tf"] = dict(raw["tf"], source="urdf")
    raw["marker"] = dict(raw["marker"], T_tcp_marker=None)
    root = results.ROOT / "runs" / "sim_latest"
    results.save.__defaults__ = (root,)
    results.load.__defaults__ = (root,)
    return raw


def run_dir():
    d = results.ROOT / "runs" / time.strftime("sim-%Y%m%d-%H%M%S")
    d.mkdir(parents=True, exist_ok=True)
    return d


def make_context(cfg, kin, box_class):
    from controller.g1_kinematics import TorsoFrames
    from controller.right_ik import RightChain
    from robot_io.g1_upper import UpperBody, _RIGHT
    from runtime import plans, world as W
    from runtime.run_g1 import home_state
    from runtime.run_label import Context, camera_K
    from .bridge import SimBridge, SimHand
    from .camera import SimCamera
    from .scene import SimScene

    raw = cfg.raw
    scene = SimScene.from_cfg(raw)
    ik = plans.ik(raw)
    frames = TorsoFrames()
    waist, left = home_state()
    upper0 = list(waist) + list(left) + list(W.home_right())

    def T_pel_H(q):
        Tp = frames.torso_from_pelvis(q[:3])
        return np.linalg.inv(Tp) @ ik.H(np.asarray([q[i] for i in _RIGHT]))

    lo, hi = kin.arm_bounds
    rlo, rhi = RightChain().bounds
    body = UpperBody(cfg.control, (tuple(lo), tuple(hi)), tuple(kin.waist_bounds[:, 2]),
                     right_bounds=(tuple(rlo), tuple(rhi)))
    bridge = SimBridge(body, upper0, cfg["robot"]["mode_machine"], on_step=lambda q: scene.step(T_pel_H(q)),
                       rate_hz=raw["sim"]["rate_hz"]).connect()
    K, size = camera_K(cfg)

    class SimContext(Context):
        dummy = True  # posture は箱の検出を待たない

        def camera(self):
            if self._camera is None:
                self._camera = SimCamera(scene, bridge, K, size, lambda: T_pel_H(np.asarray(bridge.latest().upper)))
            return self._camera

        def hand(self):
            if self._hand is None:
                self._hand = SimHand()
                print("右手: シミュレーション（HOME 済み）")
            return self._hand

    ctx = SimContext(cfg, kin, bridge, box_class, interactive=False)
    ctx.sim = scene
    return ctx


def box_detect(ctx):
    """箱の姿勢はシミュレーションの真値（pelvis）を、いまの torso ← pelvis で torso に直す。"""
    import cv2
    from runtime import world as W
    from runtime.motion import snapshot
    from runtime.plans import project
    scene = ctx.sim
    Tp = ctx.frames().torso_from_pelvis_now()
    if ctx.world is None:
        try:
            ctx.world = W.live_world(ctx.cfg, Tp)
        except RuntimeError:
            ctx.world = W.live_world(ctx.cfg, Tp, {}, ctx.cfg["labels"]["desk_z_pelvis_m"])
    ctx.world["box"] = dict(T=Tp @ scene.box.T, size=np.asarray(scene.box.size, float))
    W.save_box(ctx.world, source="sim")
    top = Tp @ scene.box.T @ [0, 0, scene.box.size[2] / 2, 1.]
    T_opt = Tp @ ctx.camera().T_pel_opt(ctx.bridge.latest().waist)

    def draw(view, f):
        u, v = project(T_opt, f.K, [top[:3]])[0]
        if np.isfinite(u):
            cv2.drawMarker(view, (int(u), int(v)), (255, 0, 0), cv2.MARKER_CROSS, 30, 2)
    snapshot(ctx, "4_box_detect", draw)
    p = scene.box.T[:3, 3]
    print("[box_detect] シミュレーションの真値: 箱の中心 pelvis (%.3f, %.3f, %.3f) m" % tuple(p))


def report(ctx):
    s = ctx.sim.summary()
    print("[sim] 取った・貼った: %s" % ([e["kind"] for e in s["events"]] or "なし"))
    print("[sim] 押し込みの最大（相手ごと、mm）: %s" % s["squeeze_mm"])
    print("[sim] 手に持っている: %s、箱に貼った枚数: %d、山の残り: %s" % (s["holding"], s["on_box"], s["left"]))
    return s
