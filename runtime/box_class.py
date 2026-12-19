"""箱の判定のスタブ。判定のロジックはまだ作らず、A、B、C、除外をランダムに返す。

OCR の結果（runtime/ocr.py が runs/latest/ocr.json に保存する、4面の並びとラベルの文字の配列）は読んで記録だけする。
あとで OCR の結果から判定する実装に差し替えるときも、classify_box の入出力（4通りの文字列）は変えない。
"""
import random

from .label_config import BOX_CLASSES


def load_ocr_sides():
    """箱検査の ocr の結果 (side_order, labels_by_side)。なければ (None, None)。"""
    from . import results
    try:
        d = results.load("ocr")
    except RuntimeError:
        return None, None
    if "labels_by_side" not in d:  # 配列を持たない古い結果
        from .ocr import labels_by_side
        return [f["face"] for f in d["faces"]], labels_by_side(d["faces"])
    return d["side_order"], d["labels_by_side"]


def classify_box(cfg, override=None, labels_by_side=None, rng=random):
    """`A`、`B`、`C`、`excluded` のどれかを返す。

    override（--box-class）があればそれ、なければ box_class.stub。stub が random ならランダムに選ぶ
    （labels_by_side はまだ判定に使わない）。
    """
    value = override if override is not None else cfg["box_class"]["stub"]
    if value == "random":
        value = rng.choice(BOX_CLASSES)
    if value not in BOX_CLASSES:
        raise ValueError("箱の判定 %r は %s のどれでもない" % (value, "/".join(BOX_CLASSES)))
    return value
