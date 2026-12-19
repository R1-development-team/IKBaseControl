#!/usr/bin/env python3
"""box_detect の工程だけを動かす。前の工程の結果は runs/latest/ から読む。

  python scripts/labeling/4_box_detect.py                       # 実機
  python scripts/labeling/4_box_detect.py --check-ik            # 動かさずに IK・干渉・画角だけ確認
  python scripts/labeling/4_box_detect.py --check-ik --offline  # 実機なし（立ち姿勢の記録と設定の置き場所）
"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from runtime.run_label import main  # noqa: E402

if __name__ == "__main__":  # 計画のプロセス（spawn）がこのファイルを読み直しても動かないように
    sys.exit(main(["--only", "box_detect"] + sys.argv[1:]))
