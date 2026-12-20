#!/usr/bin/env python3
"""腰の角度ごとに、机に平置きした山へ水平の右手が届く範囲と、頭部カメラの画角に入る範囲を地図で表示する（tasks 1.6）。

実機なし（URDF と設定だけ）。山の置き場所（labels.workspace）、箱の置き場所（attach.box_region）、
腰の角度（waist.pitch_deg）を決めるのに使う。

  python scripts/labeling/check_reach.py                       # 腰 5, 7.5, 10°（posture が止まりうる範囲）
  python scripts/labeling/check_reach.py --pitch 7 12 --height 0.01
  python scripts/labeling/check_reach.py --box                 # 箱の上面中央（机 + 箱の高さ）で調べる

記号: # 届き、画角に入る / r 届くが画角の外 / v 画角に入るが届かない / . どちらもだめ
届くは、予備位置と押し付けの下端の IK が、自分の体に近づきすぎずに解けること（経路の干渉は run_label --check-ik で見る）。
"""
import argparse
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from controller.g1_kinematics import TorsoFrames  # noqa: E402
from controller.label import Scene, Stack, attach_targets, body_accept, take_targets  # noqa: E402
from controller.right_ik import level_target  # noqa: E402
from runtime import plans, world as W  # noqa: E402
from runtime.label_config import DEFAULT, load  # noqa: E402
from runtime.run_label import camera_K  # noqa: E402


def cell(cfg, solver, Tp, T_opt, K, size_px, x, y, z, yaw_deg, box, accept=None):
    R, t = Tp[:3, :3], Tp[:3, 3]
    up = R @ [0., 0., 1.]
    center = R @ [x, y, z] + t
    long = W.level_dir(Tp, up, yaw_deg)
    if box:
        targets = attach_targets(level_target(center, up, long), up, cfg.raw)
        corners = [center]
    else:
        stack = Stack("S", center, up, long)
        targets = take_targets(stack, cfg.raw)
        size = cfg["labels"]["size_m"]
        T = stack.frame()
        corners = [T[:3, :3] @ [sx * size[0] / 2, sy * size[1] / 2, 0] + T[:3, 3]
                   for sx in (-1, 1) for sy in (-1, 1)]
    q = None
    reach = True
    for name in ("pre", "bottom"):
        sol = solver.solve(targets[name], q, accept)
        if not sol.ok and q is not None:
            sol = solver.solve(targets[name], accept=accept)
        if not sol.ok:
            reach = False
            break
        q = sol.q
    uv = plans.project(T_opt, K, corners)
    w, h = size_px
    margin = 10
    view = bool(np.all(np.isfinite(uv)) and np.all((uv[:, 0] >= margin) & (uv[:, 0] < w - margin)
                                                   & (uv[:, 1] >= margin) & (uv[:, 1] < h - margin)))
    return "#" if reach and view else "r" if reach else "v" if view else "."


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument("--config", default=str(DEFAULT))
    p.add_argument("--pitch", type=float, nargs="+", default=[5, 7.5, 10])
    p.add_argument("--height", type=float, default=None, help="机から山の上面までの高さ（既定 labels.offline_platform_m + offline_stack_m）")
    p.add_argument("--box", action="store_true", help="箱の上面中央で調べる")
    p.add_argument("--x", type=float, nargs=3, default=[.14, .40, .02], metavar=("MIN", "MAX", "STEP"))
    p.add_argument("--y", type=float, nargs=3, default=[-.40, .12, .04], metavar=("MIN", "MAX", "STEP"))
    a = p.parse_args(argv)
    cfg = load(a.config)
    solver = plans.ik(cfg.raw)
    K, size_px = camera_K(cfg)
    L = cfg["labels"]
    z = L["desk_z_pelvis_m"] + (cfg["perception"]["box_size_m"][2] if a.box else
                                 (L["offline_platform_m"] + L["offline_stack_m"] if a.height is None else a.height))
    xs = np.arange(a.x[0], a.x[1] + 1e-9, a.x[2])
    ys = np.arange(a.y[1], a.y[0] - 1e-9, -a.y[2])  # 左（+y）から右へ
    tf = TorsoFrames()
    T_opt = tf.torso_from_optical()
    print("%s の上面 pelvis z %.3f m、長辺の向き %.0f°" % ("箱" if a.box else "山", z, L["preferred_yaw_deg"]))
    for pitch in a.pitch:
        waist = W.home_waist()
        waist[2] = np.radians(pitch)
        Tp = tf.torso_from_pelvis(waist)
        body = plans.body_of(cfg.raw, dict(T_torso_pelvis=Tp, waist=list(waist)))
        accept = None if body is None else body_accept(
            solver, Scene(cfg.raw["labeling"]["clearance_m"], [("自分の体", body)]), a.box)
        print("\n腰 %.0f°（行: pelvis x、列: pelvis y を左 %.2f から右 %.2f へ）" % (pitch, ys[0], ys[-1]))
        print("  x\\y  " + "".join("%6.2f" % y if i % 2 == 0 else "      " for i, y in enumerate(ys))[:6 * len(ys)])
        for x in xs[::-1]:
            row = "".join(cell(cfg, solver, Tp, T_opt, K, size_px, x, y, z, L["preferred_yaw_deg"], a.box, accept) + "  "
                          for y in ys)
            print(" %.2f   %s" % (x, row))
    return 0


if __name__ == "__main__":
    sys.exit(main())
