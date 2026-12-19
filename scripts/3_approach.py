#!/usr/bin/env python3
"""approach の工程だけを動かす。前の工程の結果は runs/latest/ から読む。

  python scripts/3_approach.py              # 実機
  python scripts/3_approach.py --check-ik   # 動かさずに IK と可動範囲だけ確認
"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from runtime.run_g1 import main  # noqa: E402

if __name__ == "__main__":  # 計画のプロセス（spawn）がこのファイルを読み直しても動かないように
    sys.exit(main(["--only", "approach"] + sys.argv[1:]))
