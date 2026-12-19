#!/usr/bin/env python3
"""左腕と腰ピッチを、立ち姿勢の記録（assets/g1/g1_home.json）へ戻すだけ。

  python scripts/home.py              # 実機: 左腕を戻してから腰を起こし、Enter で arm_sdk を手放す
  python scripts/home.py --check-ik   # 動かさずに、いまの姿勢との差と可動範囲だけ確認

順番は、腕を先に（机や箱から離れる向き）、腰を後に。腕は関節空間の直線を1本の軌道としてたどる
（箱・机との干渉は確かめない。箱を持ったまま・机の近くで使うときは注意）。
吸着ハンドには触れない。腰 yaw・roll と右腕は、ほかの工程と同じく計測値のまま固定する。
"""
import argparse
import math
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import numpy as np  # noqa: E402

from controller.g1_kinematics import G1Kinematics  # noqa: E402
from robot_io.g1_bridge import G1Bridge, open_sdk  # noqa: E402
from robot_io.g1_upper import UpperBody  # noqa: E402
from runtime.config import DEFAULT, load  # noqa: E402
from runtime.run_g1 import HOME, home_state  # noqa: E402


class Ctx:
    def __init__(self, cfg, bridge):
        self.cfg, self.bridge = cfg, bridge


def check(kin, waist_home, arm_home):
    """home の目標が、指令で受け付ける範囲に入っているか。入っていなければ理由。"""
    lo, hi = kin.arm_bounds
    out = [i for i, (q, l, h) in enumerate(zip(arm_home, lo, hi)) if not l <= q <= h]
    if out:
        return "左腕の関節 %s が URDF の可動範囲外" % out
    plo, phi = kin.waist_bounds[:, 2]
    if not plo <= waist_home[2] <= phi:
        return "腰ピッチ %.2f° が可動範囲外" % math.degrees(waist_home[2])
    return None


def report(sample, waist_home, arm_home):
    d_arm = np.degrees(np.asarray(arm_home) - np.asarray(sample.arm))
    print("[home] 腰ピッチ: 現在 %.2f° → %.2f°" % (math.degrees(sample.waist_pitch), math.degrees(waist_home[2])))
    print("[home] 左腕の差 [deg]: %s（最大 %.1f°）" % (np.array2string(d_arm, precision=1), np.max(np.abs(d_arm))))


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--config", default=str(DEFAULT))
    p.add_argument("--check-ik", action="store_true", help="動かさずに、差と可動範囲だけ確認する")
    a = p.parse_args(argv)
    cfg, kin = load(a.config), G1Kinematics()
    waist_home, arm_home = home_state()
    why = check(kin, waist_home, arm_home)
    print("[home] 目標: %s" % HOME.name)

    body = None
    if not a.check_ik:
        lo, hi = kin.arm_bounds
        body = UpperBody(cfg.control, (tuple(lo), tuple(hi)), tuple(kin.waist_bounds[:, 2]))
    bridge = G1Bridge(open_sdk(cfg["robot"]["interface"], cfg["robot"]["domain"]), body).connect()
    try:
        report(bridge.latest(timeout=2.), waist_home, arm_home)
        if why:
            print("[home] NG: %s" % why)
            return 1
        if a.check_ik:
            print("[home] 可動範囲 OK")
            return 0
        # 重い import を arm_sdk を握る前に済ませる（握った後だと rt/lowstate の受信が止まる）
        from runtime.posture import bend_to
        from runtime.trajectory import follow
        import runtime.approach  # noqa: F401  follow が使う
        input("外部の非常停止を手元に置いて Enter で開始（Ctrl-C で中止）: ")
        bridge.acquire()
        deadline = time.monotonic() + UpperBody.RAMP_NS / 1e9 + 1.
        while not bridge.ready:  # 計測値のまま重みを上げる
            if time.monotonic() > deadline:
                raise RuntimeError(bridge.fault or "arm_sdk の重みが上がらない")
            time.sleep(.01)
        ctx = Ctx(cfg, bridge)
        print("[home] 左腕を戻す")
        follow(ctx, [np.asarray(arm_home)], cfg["ik"]["joint_tol_rad"])
        print("[home] 腰ピッチを %.2f° へ" % math.degrees(waist_home[2]))
        bend_to(ctx, waist_home[2])
        report(bridge.latest(), waist_home, arm_home)
        input("姿勢を保持しています。Enter で arm_sdk を手放します: ")
        return 0
    except KeyboardInterrupt:
        print("\n中止")
        return 1
    except Exception as exc:
        print("停止: %s" % exc)
        return 1
    finally:
        bridge.close()
        if bridge.fault:
            print("fault: %s" % bridge.fault)


if __name__ == "__main__":
    sys.exit(main())
