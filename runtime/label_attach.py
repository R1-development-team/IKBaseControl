"""label_attach の工程: 持っている荷札を、置いた箱の上面中央に貼り、手を離して開始姿勢へ戻る。

単独で動かせる: 箱は runs/latest/box_detect.json、山（干渉の相手）は label_detect.json から読む。
右手に荷札を持った状態から始める（単独のときは確かめてから進む）。
"""
import numpy as np

from . import offload, plans
from .motion import align, press_and_lift, return_to_start, snapshot, walk


def best_plan(ctx, q_start):
    raw, world = ctx.cfg.raw, ctx.world
    jobs = plans.attach_jobs(raw)
    import functools
    fn = functools.partial(_attach_job, raw, world, q_start)
    found = plans.best_attach(offload.map(fn, jobs))
    return found


def _attach_job(raw, world, q_start, job):
    index, raise_m = job
    return plans.plan_attach_one(raw, world, index, raise_m, q_start)


def run_label_attach(ctx):
    ctx.ensure_world(box=True)
    ctx.ensure_posture()
    a = ctx.cfg["attach"]
    if not ctx.holding:
        ctx.confirm("右手に荷札を正しく持っていますか。Enter で貼りに進みます（Ctrl-C で中止）: ")
        ctx.holding = True
    q_start = np.asarray(ctx.bridge.latest().right_arm, float)
    plan = best_plan(ctx, q_start)
    if plan is None:
        raise RuntimeError("貼る経路が解けない（4つの向き × 待機位置の高さ）")
    index, raise_m = plan.targets["index"], plan.targets["raise_m"]
    print("[label_attach] 向き %d、待機位置 +%.2f m、干渉の余裕 %.1f mm" % (index, raise_m, 1000 * plan.clearance_m))
    walk(ctx, plan.approach)
    import functools
    replan = functools.partial(plans.plan_attach_one, ctx.cfg.raw, ctx.world, index, raise_m, q_start)
    E, plan = align(ctx, "label_attach", replan, plan)
    press_and_lift(ctx, plan, a["hold_s"], ctx.cfg["take"]["speed_ratio"], stage="5_attach")
    ctx.holding = False  # 面ファスナーで箱に残る前提（画像で確かめる）
    ctx.record["attach"] = dict(index=index, raise_m=raise_m, clearance_m=plan.clearance_m,
                                image=snapshot(ctx, "6_attach"), E=E)
    return_to_start(ctx)
    snapshot(ctx, "7_end")
    print("[label_attach] 完了")
