"""動かす前の自己干渉の確認（全工程の共通）。腕の経路と腰の角度を、いまの残りの関節角と合わせて全身で調べる。

計画（approach、提示、荷札の取る・貼る）は自分の体を障害物として避けるが、ここは指令する直前の最後の確認。
余裕が self_collision.clearance_m より小さくなる経路は動かさずに止める。開始姿勢がもともと近いときは、
そこより近づかなければ通す（離れる方向の動きを拒まないため）。
重い計算は計画用の別プロセス（runtime/offload.py）で行う（rt/lowstate の受信を止めないため）。
"""
import numpy as np

SLACK = .002  # 開始姿勢がもともと近いとき、そこからこれ以上は近づかないこと


def settings(cfg):
    """設定の self_collision の節（なければ空 = 調べない。config/sequence.yaml と labeling.yaml には必ずある）。"""
    raw = getattr(cfg, "raw", cfg)
    return raw.get("self_collision", {}) if isinstance(raw, dict) else {}


def enabled(cfg):
    return bool(settings(cfg).get("enabled", False))


def clearance(cfg):
    return float(settings(cfg).get("clearance_m", .01))


def held_box(ctx):
    """左手で持っている箱（箱検査の grasp の後）。なければ None。"""
    if getattr(ctx, "grasped", False) and getattr(ctx, "lift", None) and getattr(ctx, "approach", None):
        size = ctx.approach.get("size_m")
        if size is not None:
            return ("left", np.asarray(ctx.lift["T_tcp_box"], float), np.asarray(size, float), "left_suction_tcp")
    return None


def body_spec(ctx, waist, side, offline=False):
    """計画で避ける自分の体（動かさない側の腕と腰）: (関節角の dict, clearance)。設定で切っていれば None。"""
    if not enabled(ctx.cfg):
        return None
    from controller.self_collision import joint_dict
    from .world import home_right
    if offline or ctx.bridge is None:
        import json
        from controller.g1_kinematics import ARM_NAMES
        from . import results
        joints = json.loads(results.HOME.read_text())["joint_positions_rad"]
        left, right = [joints[n] for n in ARM_NAMES], list(home_right())
    else:
        sample = ctx.bridge.latest()
        left, right = list(sample.arm), list(sample.right_arm)
    return (joint_dict(list(waist), None if side == "left" else left, None if side == "right" else right),
            clearance(ctx.cfg))


def states_for(sample, side=None, path=(), waist_pitches=()):
    from controller.self_collision import joint_dict
    waist, left, right = list(sample.waist), list(sample.arm), list(sample.right_arm)
    out = [joint_dict(waist, left, right)]
    for q in path:
        out.append(joint_dict(waist, q if side == "left" else left, q if side == "right" else right))
    for p in waist_pitches:
        out.append(joint_dict([waist[0], waist[1], p], left, right))
    return out


def judge(states, clear, held):
    """(ok, 最小の余裕, 組, 開始の余裕)。計画用のプロセスで呼ぶ。"""
    from controller.self_collision import path_self_margin, self_margin
    start, _ = self_margin(states[0], clear, held)
    worst, who = path_self_margin(states, clear, held)
    limit = min(0., start - SLACK)
    return worst >= limit, worst, who, start


def check(ctx, side=None, path=(), waist_pitches=(), what="経路"):
    """自己干渉があれば RuntimeError（何も指令しない）。"""
    if not enabled(ctx.cfg):
        return
    from . import offload
    states = states_for(ctx.bridge.latest(), side, [np.asarray(q, float) for q in path], waist_pitches)
    held = held_box(ctx) if side == "left" or waist_pitches else None
    ok, worst, who, start = offload.call(judge, states, clearance(ctx.cfg), held)
    if not ok:
        raise RuntimeError("自己干渉: %sで%sの余裕が %.1f mm（clearance %.0f mm、開始姿勢 %.1f mm）。動かさずに止める"
                           % (what, who, 1000 * worst, 1000 * clearance(ctx.cfg), 1000 * start))
