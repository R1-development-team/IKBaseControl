"""label_take の工程: 箱の判定と同じ名前の山から、右手で荷札を1枚取り、待機位置まで上げる。

単独で動かせる: 山は runs/latest/label_detect.json から読み、いまの tf で torso 座標に直す。
"""
import functools

import numpy as np

from . import offload, plans
from .motion import align, press_and_lift, snapshot, walk


def plan_for(ctx, q_start):
    raw, world, name = ctx.cfg.raw, ctx.world, ctx.stack_name
    plan = offload.call(plans.plan_take, raw, world, name, q_start)
    return plan, functools.partial(plans.plan_take, raw, world, name, q_start)


def run_label_take(ctx):
    ctx.ensure_world()
    ctx.ensure_posture()
    t = ctx.cfg["take"]
    hand = ctx.hand()  # 識別と HOME（開始姿勢は周りが空いている）
    print("[label_take] 山 %s から取る" % ctx.stack_name)
    q_start = np.asarray(ctx.bridge.latest().right_arm, float)
    plan, replan = plan_for(ctx, q_start)
    if not plan.ok:
        raise RuntimeError("荷札を取る経路が解けない: %s" % plan.reason)
    walk(ctx, plan.approach)
    E, plan = align(ctx, "label_take", replan, plan)
    ctx.E = E
    press_and_lift(ctx, plan, t["hold_s"], t["speed_ratio"], stage="2_take")
    ctx.holding = True  # 取れたかは画像で確かめる（自動判定はしない）
    ctx.record["take"] = dict(stack=ctx.stack_name, clearance_m=plan.clearance_m,
                              image=snapshot(ctx, "3_take"), E=E)
    walk(ctx, plan.back)  # 待機位置へ
    print("[label_take] 完了: 待機位置で保持（hand.homed=%s）" % hand.homed)
