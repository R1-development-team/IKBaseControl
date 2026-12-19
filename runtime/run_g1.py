"""IK による箱検査シーケンスの入口。

  python -m runtime.run_g1 --check-ik --until posture [--offline]
  python -m runtime.run_g1 --until posture

--check-ik は rt/arm_sdk に何も書かない（--offline なら DDS にもつながず、立ち姿勢の記録を使う）。
"""
import argparse
import json
import math
from pathlib import Path
import sys
import time

from controller.g1_kinematics import ARM_NAMES, G1Kinematics, WAIST_NAMES
from controller.waist import Settle, plan_posture
from robot_io.g1_bridge import G1Bridge, open_sdk
from robot_io.g1_upper import UpperBody
from .config import DEFAULT, load

STAGES = ("posture", "detect", "approach", "grasp", "lift", "present", "inspect", "ocr", "return")
IMPLEMENTED = ("posture",)
HOME = Path(__file__).resolve().parents[1] / "assets/g1/g1_home.json"


def stages_until(stage):
    return STAGES[:STAGES.index(stage) + 1]


def home_state():
    joints = json.loads(HOME.read_text())["joint_positions_rad"]
    return [joints[n] for n in WAIST_NAMES], [joints[n] for n in ARM_NAMES]


def report_posture(check, waist_now):
    print("[posture] 腰ピッチ: 現在 %.2f° → 目標 %.2f°（可動範囲までの余裕 %.1f°）"
          % (math.degrees(waist_now[2]), math.degrees(check.pitch_target), math.degrees(check.pitch_margin)))
    print("[posture] 曲げた後の光軸の俯角 %.1f°" % check.camera_down_deg)
    print("[posture] %s" % ("IK/可動範囲 OK" if check.ok else "NG: " + check.reason))


def check_ik(cfg, kin, until, offline):
    if offline:
        waist, _ = home_state()
        print("[check-ik] オフライン: %s の立ち姿勢を使う" % HOME.name)
    else:
        bridge = G1Bridge(open_sdk(cfg["robot"]["interface"], cfg["robot"]["domain"])).connect()
        try:
            waist = bridge.latest(timeout=2.).waist
        finally:
            bridge.close()
    ok = True
    for stage in stages_until(until):
        if stage == "posture":
            check = plan_posture(kin, waist, cfg.waist_pitch_rad)
            report_posture(check, waist)
            ok &= check.ok
        else:
            print("[%s] 未実装" % stage)
            ok = False
    return ok


def run_posture(cfg, kin, bridge):
    sample = bridge.latest()
    check = plan_posture(kin, sample.waist, cfg.waist_pitch_rad)
    report_posture(check, sample.waist)
    if not check.ok:
        raise RuntimeError(check.reason)
    w = cfg["waist"]
    bridge.acquire()
    deadline = time.monotonic() + UpperBody.RAMP_NS / 1e9 + 1.
    while not bridge.ready:  # 計測値のまま重みを上げる
        if time.monotonic() > deadline:
            raise RuntimeError(bridge.fault or "arm_sdk の重みが上がらない")
        time.sleep(.01)
    bridge.set_targets(waist_pitch=check.pitch_target)
    settle = Settle(math.radians(w["tolerance_deg"]), w["settle_s"])
    deadline = time.monotonic() + w["timeout_s"]
    while True:
        now = time.monotonic()
        error = bridge.latest().waist_pitch - check.pitch_target
        if settle.update(error, now):
            break
        if now > deadline:
            raise RuntimeError("腰ピッチが目標に入らない（誤差 %.2f°）" % math.degrees(error))
        time.sleep(.02)
    print("[posture] 完了: 腰ピッチ %.2f°" % math.degrees(bridge.latest().waist_pitch))


def main(argv=None):
    p = argparse.ArgumentParser()
    p.add_argument("--config", default=str(DEFAULT))
    p.add_argument("--until", choices=STAGES, required=True)
    p.add_argument("--check-ik", action="store_true", help="実機を動かさず IK と可動範囲だけ確認する")
    p.add_argument("--offline", action="store_true", help="--check-ik で DDS につながない")
    a = p.parse_args(argv)
    cfg, kin = load(a.config), G1Kinematics()

    if a.check_ik:
        return 0 if check_ik(cfg, kin, a.until, a.offline) else 1

    missing = [s for s in stages_until(a.until) if s not in IMPLEMENTED]
    if missing:
        print("未実装の工程: %s" % ", ".join(missing))
        return 1
    lo, hi = kin.arm_bounds
    body = UpperBody(cfg.control, (tuple(lo), tuple(hi)), tuple(kin.waist_bounds[:, 2]))
    bridge = G1Bridge(open_sdk(cfg["robot"]["interface"], cfg["robot"]["domain"]), body).connect()
    try:
        bridge.latest(timeout=2.)
        input("外部の非常停止を手元に置いて Enter で開始（Ctrl-C で中止）: ")
        for stage in stages_until(a.until):
            {"posture": run_posture}[stage](cfg, kin, bridge)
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
