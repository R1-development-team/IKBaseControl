#!/usr/bin/env python3
"""実機の試験: 箱を置かずに、ダミーの箱（config の dummy_box）をつかみにいく。

腰を曲げ（検出は待たない）、ダミーの箱の上面へ approach、吸着 ON、持上げまで、実際の動作と同じに動かす。
持上げの判定は「箱が手と一緒に動いた」とみなす。最後は Enter で置く高さへ下ろし、吸着 OFF、
approach の経路を逆にたどって開始姿勢へ戻る。

  python scripts/test_dummy_grasp.py --check-ik --offline   # DDS にもカメラにもつながず、IK と干渉だけ確認
  python scripts/test_dummy_grasp.py --check-ik             # 実機の状態で確認（指令しない）
  python scripts/test_dummy_grasp.py                        # 実機: posture → approach → grasp → lift → 戻す
  python scripts/test_dummy_grasp.py --until approach       # 上面の手前（接触位置）まで
  python scripts/test_dummy_grasp.py --until return         # 提示・4面の撮影・返却まで

ダミーの箱の位置（pelvis 座標）は config/sequence.yaml の dummy_box で変える。机はその箱の底面にあるとみなすので、
実際の机の上で試すときは、底面の高さを机の面に合わせる。
"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from runtime.run_g1 import main  # noqa: E402

if __name__ == "__main__":  # 計画のプロセス（spawn）がこのファイルを読み直しても動かないように
    args = sys.argv[1:]
    if "--until" not in args and "--only" not in args:
        args = ["--until", "lift"] + args
    sys.exit(main(["--dummy-box"] + args))
