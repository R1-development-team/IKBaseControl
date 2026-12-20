"""右手の荷札貼りシーケンスの入口。

  python -m runtime.run_label --check-ik --until label_attach --offline   # 実機なしで IK・干渉・画角を確認
  python -m runtime.run_label --until label_take        # 最初の工程から label_take まで
  python -m runtime.run_label --only label_attach       # label_attach だけ（前の工程の結果は runs/latest/ から読む）
  python -m runtime.run_label --until label_attach --box-class B

工程: posture → label_detect → label_take → box_detect → label_attach。
--check-ik は rt/arm_sdk に何も書かない（--offline なら DDS にもカメラにもつながず、立ち姿勢の記録と設定の置き場所を使う）。
箱の判定が excluded なら、rt/arm_sdk も右手のシリアルも開かずに、判定だけを result.json に書いて終わる。
"""
import argparse
import math
import sys
import time

import numpy as np

from controller.g1_kinematics import G1Kinematics
from controller.right_ik import RightChain
from controller.waist import plan_posture
from . import results, world as W
from .box_class import classify_box, load_ocr_sides
from .label_config import DEFAULT, load
from .run_g1 import report_posture

STAGES = ("posture", "label_detect", "label_take", "box_detect", "label_attach")
MOTION = ("posture", "label_take", "label_attach")  # rt/arm_sdk に指令する工程


def stages_until(stage):
    return STAGES[:STAGES.index(stage) + 1]


class Context:
    """工程の間で受け渡すもの。カメラ・tf・右手は使うときに開く。"""

    def __init__(self, cfg, kin, bridge=None, box_class="A", interactive=True):
        self.cfg, self.kin, self.bridge = cfg, kin, bridge
        self.box_class = box_class
        self.stack_name = box_class
        self.world = None
        self.posture_done = False
        self.holding = False  # 右手に荷札を持っている
        self.E = None
        self.trail = []  # 通った右腕の姿勢（先頭が開始姿勢）
        self.record = {}
        self.run_dir = None
        self.interactive = interactive
        self.pitch_rad = cfg.waist_pitch_rad  # --check-ik --offline で仮定する腰の角度
        self._camera = self._frames = self._hand = None

    def camera(self):
        if self._camera is None:
            from .ros_camera import HeadCamera
            self._camera = HeadCamera(self.cfg["camera"], self.cfg["tf"])
        return self._camera

    def frames(self):
        if self._frames is None:
            from .frames import FrameSource
            camera = None if self.cfg["tf"]["source"] == "urdf" else self.camera()
            self._frames = FrameSource(self.cfg["tf"], camera, self.bridge)
        return self._frames

    def hand(self):
        if self._hand is None:
            from robot_io.labeler_hand import LabelerHand
            h = self.cfg["hand"]
            self._hand = LabelerHand.open(h["port"], h["identify_timeout_s"])
            print("右手を識別: %s" % (self._hand.identity,))
            self._hand.home(h["home_timeout_s"])
            print("右手: HOME（カム 45°）")
        return self._hand

    def confirm(self, prompt):
        if self.interactive:
            input(prompt)

    def ensure_posture(self):
        """指令する工程の前に、腰が posture の角度になっていなければ曲げる（単独実行のとき）。"""
        if not self.posture_done:
            from .posture import run_posture
            run_posture(self)
        if not self.trail:
            self.trail = [np.asarray(self.bridge.latest().right_arm, float)]

    def ensure_world(self, box=False):
        """山（と箱）を、この実行で測ったもの、なければ runs/latest から用意する。"""
        Tp = self.frames().torso_from_pelvis_now()
        if self.world is None:
            self.world = W.live_world(self.cfg, Tp)
        if box and self.world.get("box") is None:
            self.world["box"] = W.load_box(Tp)
        if self.stack_name not in self.world["stacks"]:
            raise RuntimeError("山 %s が label_detect の結果にない" % self.stack_name)
        sample = self.bridge.latest()  # 自己干渉の確認に使う、いまの腰と左腕
        self.world["waist"], self.world["left_arm"] = list(sample.waist), list(sample.arm)

    def close(self):
        if self._hand is not None:
            self._hand.close()
        if self._camera is not None:
            self._camera.close()
        if self.bridge is not None:
            self.bridge.close()
            if self.bridge.fault:
                print("fault: %s" % self.bridge.fault)


# -- --check-ik --

def report_plan(stage, plan, world):
    print("[%s] %s（干渉の余裕 %.1f mm%s）" % (stage, "OK" if plan.ok else "NG: " + plan.reason,
                                            1000 * plan.clearance_m if np.isfinite(plan.clearance_m) else np.inf,
                                            "、待機位置まで: " + plan.method if plan.method else ""))
    for name, sol in plan.solutions.items():
        T = plan.targets.get(name)
        where = "" if T is None else " pelvis (%.3f, %.3f, %.3f)" % tuple(W.to_pelvis(world, T[:3, 3]))
        print("[%s]   %-6s%s: 残差 %.1f mm、傾き %.2f°、長辺 %.1f°、可動範囲までの余裕 %.2f rad%s"
              % (stage, name, where, 1000 * sol.residual_m, sol.tilt_deg, sol.yaw_deg, sol.margin_rad,
                 "" if sol.ok else "（%s）" % sol.reason))


def camera_K(cfg):
    c = cfg["camera"]
    w, h = c["nominal_size"]
    return np.array([[c["nominal_fx"], 0, w / 2], [0, c["nominal_fx"], h / 2], [0, 0, 1.]]), (w, h)


def report_view(ctx, stage, world, T_opt, points, label):
    """points（torso）の画像上の位置。画角の外なら NG。"""
    from .plans import project
    K, (w, h) = camera_K(ctx.cfg)
    uv = project(T_opt, K, points)
    inside = np.all(np.isfinite(uv), axis=1) & (uv[:, 0] >= 0) & (uv[:, 0] < w) & (uv[:, 1] >= 0) & (uv[:, 1] < h)
    print("[%s] %s の画像上の位置: %s%s" % (stage, label, " ".join("(%.0f,%.0f)" % tuple(p) for p in uv),
                                        "" if inside.all() else "  ← 画角の外"))
    return bool(inside.all())


def marker_view(ctx, stage, plan, T_opt):
    """予備位置の FK でのマーカーの法線と光軸の角度、画像上の位置（tasks 4.3）。"""
    markers = ctx.cfg.T_marker_H
    if markers is None or "pre" not in plan.solutions:
        print("[%s] marker.T_tcp_marker がないので、マーカーの見え方は確かめない" % stage)
        return True
    from .plans import ik, project
    H = ik(ctx.cfg.raw).H(plan.solutions["pre"].q)
    K, (w, h) = camera_K(ctx.cfg)
    any_ok = False
    for i, T_marker_H in sorted(markers.items()):
        T_marker = H @ np.linalg.inv(T_marker_H)
        to_cam = T_opt[:3, 3] - T_marker[:3, 3]
        angle = math.degrees(math.acos(np.clip(T_marker[:3, 2] @ to_cam / np.linalg.norm(to_cam), -1, 1)))
        u, v = project(T_opt, K, [T_marker[:3, 3]])[0]
        ok = angle < 60 and 0 <= u < w and 0 <= v < h
        any_ok |= ok
        print("[%s] マーカー ID%d: 法線とカメラへの向きの角度 %.0f°、画像上 (%.0f, %.0f)%s"
              % (stage, i, angle, u, v, "" if ok else "  ← 見えない可能性"))
    return any_ok


def check_ik(ctx, stages, offline):
    from controller.g1_kinematics import TorsoFrames
    from . import plans
    if offline:
        waist = list(W.home_waist())
        waist[2] = ctx.pitch_rad
        q_right = W.home_right()
        print("[check-ik] オフライン: %s の立ち姿勢、腰ピッチ %.1f°、山と箱は設定の置き場所"
              % (results.HOME.name, math.degrees(waist[2])))
        world = W.offline_world(ctx.cfg, waist)
        T_opt = TorsoFrames().torso_from_optical()
    else:
        sample = ctx.bridge.latest(timeout=2.)
        waist, q_right = list(sample.waist), np.asarray(sample.right_arm, float)
        world = None
        T_opt = TorsoFrames().torso_from_optical()
    ok = True
    if "posture" in stages:
        check = plan_posture(ctx.kin, waist, ctx.cfg.waist_pitch_rad)
        report_posture(check, waist)
        ok &= check.ok
    if world is None:  # 実機: 認識は動かす（ロボットは動かさない）。なければ runs/latest から
        if "label_detect" in stages:
            from .label_detect import run_label_detect
            run_label_detect(ctx)
        if "box_detect" in stages:
            from .box_detect import run_box_detect
            run_box_detect(ctx)
        ctx.ensure_world(box="label_attach" in stages)
        world = ctx.world
    if "label_detect" in stages:
        for name, s in world["stacks"].items():
            corners = corners_of(s, ctx.cfg["labels"]["size_m"])
            ok &= report_view(ctx, "label_detect", world, T_opt, corners, "山 %s の4隅" % name)
    q_after_take = q_right
    if "label_take" in stages or ("label_attach" in stages and "label_take" not in stages and offline):
        plan = plans.plan_take(ctx.cfg.raw, world, ctx.stack_name, q_right)
        report_plan("label_take（山 %s）" % ctx.stack_name, plan, world)
        ok &= plan.ok and marker_view(ctx, "label_take", plan, T_opt)
        if plan.ok and "label_take" in stages:
            q_after_take = plan.solutions["wait"].q
    if "box_detect" in stages and world.get("box") is not None:
        T = world["box"]["T"]
        top = T[:3, 3] + T[:3, 2] * world["box"]["size"][2] / 2
        ok &= report_view(ctx, "box_detect", world, T_opt, [top], "箱の上面中央")
    if "label_attach" in stages:
        plan = plans.best_attach([plans.plan_attach_one(ctx.cfg.raw, world, i, r, q_after_take)
                                  for i, r in plans.attach_jobs(ctx.cfg.raw)])
        if plan is None:
            print("[label_attach] NG: 4つの向き × 待機位置の高さのどれも解けない")
            ok = False
        else:
            print("[label_attach] 向き %d、待機位置 +%.2f m" % (plan.targets["index"], plan.targets["raise_m"]))
            report_plan("label_attach", plan, world)
            ok &= marker_view(ctx, "label_attach", plan, T_opt)
    return ok


def corners_of(stack, size):
    from controller.label import level_target
    T = level_target(stack["center"], stack["up"], stack["long"])
    return [T[:3, :3] @ [sx * size[0] / 2, sy * size[1] / 2, 0] + T[:3, 3] for sx, sy in
            ((-1, -1), (1, -1), (1, 1), (-1, 1))]


# -- 実行 --

def warmup(ctx, stages):
    """arm_sdk を握る前に、重い import と IK の準備を済ませる（rt/lowstate の途切れを避けるため）。"""
    t = time.monotonic()
    from . import label_attach, label_detect, label_take, box_detect, motion, plans  # noqa: F401
    if ctx.cfg["tf"]["source"] == "tf" and any(s != "posture" for s in stages):
        ctx.frames()
    if any(s in ("label_take", "label_attach") for s in stages):
        from . import offload
        offload.start(label_raw=ctx.cfg.raw)
    print("[準備] %.1f 秒" % (time.monotonic() - t))


def run_stage(ctx, stage):
    if stage == "posture":
        from .posture import run_posture
        run_posture(ctx)
        ctx.trail = [np.asarray(ctx.bridge.latest().right_arm, float)]
    elif stage == "label_detect":
        from .label_detect import run_label_detect
        run_label_detect(ctx)
    elif stage == "label_take":
        from .label_take import run_label_take
        run_label_take(ctx)
    elif stage == "box_detect":
        if getattr(ctx, "sim", None) is not None:
            from sim.run import box_detect
            box_detect(ctx)
        else:
            from .box_detect import run_box_detect
            run_box_detect(ctx)
    elif stage == "label_attach":
        from .label_attach import run_label_attach
        run_label_attach(ctx)


def finish_holding(ctx):
    """途中で止めたとき、右手は通った経路を逆にたどって開始姿勢へ戻す（荷札は持ったまま）。"""
    from .motion import return_to_start
    if ctx.bridge is None or not ctx.bridge.ready or len(ctx.trail) <= 1:
        return
    try:
        ctx.confirm("Enter で通った経路を逆にたどって右手を開始姿勢へ戻します（Ctrl-C でこのまま止める）: ")
        return_to_start(ctx)
    except KeyboardInterrupt:
        print("\n戻さずに止める")
    except Exception as exc:
        print("戻せない: %s" % exc)


def run_sim(cfg, kin, box_class, stages, record):
    """--sim: 工程は実機と同じコードを通す（sim/run.py）。"""
    from sim import run as sim
    ctx = sim.make_context(cfg, kin, box_class)
    ctx.run_dir, ctx.record = sim.run_dir(), record
    done, ok = [], False
    try:
        warmup(ctx, stages)
        for stage in stages:
            run_stage(ctx, stage)
            done.append(stage)
        if ctx.holding and len(ctx.trail) > 1:
            finish_holding(ctx)
        ok = True
    except Exception as exc:
        print("停止: %s" % exc)
        finish_holding(ctx)
    finally:
        summary = sim.report(ctx)
        results.save_result(ctx.run_dir, dict(record, done=done, holding=ctx.holding, sim=summary))
        ctx.close()
        from . import offload
        offload.stop()
    return 0 if ok else 1


def main(argv=None):
    p = argparse.ArgumentParser()
    p.add_argument("--config", default=str(DEFAULT))
    which = p.add_mutually_exclusive_group(required=True)
    which.add_argument("--until", choices=STAGES, help="最初の工程からここまで")
    which.add_argument("--only", choices=STAGES, help="この工程だけ（前の工程の結果は runs/latest/ から読む）")
    p.add_argument("--check-ik", action="store_true", help="実機を動かさず IK・干渉・画角だけ確認する")
    p.add_argument("--offline", action="store_true", help="--check-ik で DDS にもカメラにもつながない")
    p.add_argument("--box-class", choices=("A", "B", "C", "excluded"), help="箱の判定のスタブの値")
    p.add_argument("--sim", action="store_true", help="実機の代わりに sim/ の簡易シミュレータで動かす")
    p.add_argument("--pitch-deg", type=float, help="waist.pitch_deg を上書きする（5〜10。--check-ik で1つの角度だけ確かめるとき）")
    a = p.parse_args(argv)
    cfg = load(a.config)
    if a.pitch_deg is not None:
        from .label_config import from_raw
        raw = dict(cfg.raw, waist=dict(cfg.raw["waist"], pitch_deg=a.pitch_deg,
                                       max_pitch_deg=max(a.pitch_deg, cfg["waist"]["max_pitch_deg"])))
        cfg = from_raw(raw)
    if a.sim:
        from sim.run import setup
        from .label_config import from_raw
        cfg = from_raw(setup(cfg.raw))
    stages = (a.only,) if a.only else stages_until(a.until)
    side_order, sides = load_ocr_sides()  # 箱検査の OCR（4面の並びとラベルの文字）。判定にはまだ使わない
    box_class = classify_box(cfg, a.box_class, sides)
    run_dir = None if a.check_ik else results.run_dir()
    record = dict(box_class=box_class, stages=list(stages), check_ik=a.check_ik,
                  ocr=dict(side_order=side_order, labels_by_side=sides))
    print("OCR（面の並び %s）: %s" % (side_order, sides))
    print("箱の判定: %s%s" % (box_class, "" if a.box_class else "（%s）" % cfg["box_class"]["stub"]))
    if box_class == "excluded":  # 何もしない
        print("除外の箱なので、荷札は貼らない")
        if run_dir is not None:
            results.save_result(run_dir, dict(record, done=[]))
        return 0

    kin = G1Kinematics()
    if a.sim:
        return run_sim(cfg, kin, box_class, stages, record)
    if a.check_ik:
        bridge = None
        if not a.offline:
            from robot_io.g1_bridge import G1Bridge, open_sdk
            bridge = G1Bridge(open_sdk(cfg["robot"]["interface"], cfg["robot"]["domain"])).connect()
        ctx = Context(cfg, kin, bridge, box_class, interactive=False)
        try:
            if a.offline and a.pitch_deg is None:
                # posture は箱の検出が動いた角度（pitch_deg〜max_pitch_deg）で止まるので、両端で確かめる
                ok = True
                for pitch in sorted({cfg.waist_pitch_rad, cfg.waist_max_pitch_rad}):
                    ctx.pitch_rad = pitch
                    print("\n===== 腰 %.1f° =====" % math.degrees(pitch))
                    ok &= check_ik(ctx, stages, a.offline)
            else:
                ok = check_ik(ctx, stages, a.offline)
            print("[check-ik] %s" % ("すべて OK" if ok else "NG がある"))
            return 0 if ok else 1
        except Exception as exc:
            print("停止: %s" % exc)
            return 1
        finally:
            ctx.close()

    from robot_io.g1_bridge import G1Bridge, open_sdk
    from robot_io.g1_upper import UpperBody
    moves = any(s in MOTION for s in stages)
    body = None
    if moves:  # 動かない工程だけなら arm_sdk には触れない（読み取り専用）
        lo, hi = kin.arm_bounds
        rlo, rhi = RightChain().bounds
        body = UpperBody(cfg.control, (tuple(lo), tuple(hi)), tuple(kin.waist_bounds[:, 2]),
                         right_bounds=(tuple(rlo), tuple(rhi)))
    bridge = G1Bridge(open_sdk(cfg["robot"]["interface"], cfg["robot"]["domain"]), body).connect()
    ctx = Context(cfg, kin, bridge, box_class)
    ctx.run_dir, ctx.record = run_dir, record
    done = []
    try:
        bridge.latest(timeout=2.)
        if moves:
            warmup(ctx, stages)
            input("外部の非常停止を手元に置いて Enter で開始（Ctrl-C で中止）: ")
        for stage in stages:
            run_stage(ctx, stage)
            done.append(stage)
        if ctx.holding or (moves and len(ctx.trail) > 1):
            finish_holding(ctx)
        if moves:
            input("姿勢を保持しています。Enter で arm_sdk を手放します: ")
        return 0
    except KeyboardInterrupt:
        print("\n中止")
        return 1
    except Exception as exc:
        print("停止: %s" % exc)
        finish_holding(ctx)
        return 1
    finally:
        results.save_result(run_dir, dict(record, done=done, holding=ctx.holding))
        ctx.close()
        from . import offload
        offload.stop()


if __name__ == "__main__":
    sys.exit(main())
