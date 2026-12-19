"""warmup: 実機（SDK・カメラ）につながず、準備の import が通る。OCR の工程を含まなければ Pillow が無くてもよい。"""
import subprocess
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
NO_PIL = "import sys; sys.modules['PIL'] = None\n"  # Pillow が入っていない環境の代わり
WARMUP = "from runtime import run_g1 as r; r.warmup(r.Context(r.load(), None), %r)\n"


def run(code):
    return subprocess.run([sys.executable, "-c", code], cwd=ROOT, capture_output=True, text=True, timeout=120)


def test_posture_warmup_without_pillow():
    out = run(NO_PIL + WARMUP % ["posture"])
    assert out.returncode == 0, out.stderr
    assert "[準備]" in out.stdout


def test_ocr_imports_with_pillow():
    pytest.importorskip("PIL")
    out = run("import runtime.ocr\n")
    assert out.returncode == 0, out.stderr
