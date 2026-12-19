"""箱の判定のスタブ。あとで OCR の結果から判定する実装に差し替えるときも、入出力（4通りの文字列）は変えない。"""
from .label_config import BOX_CLASSES


def classify_box(cfg, override=None):
    """`A`、`B`、`C`、`excluded` のどれかを返す。override（--box-class）がなければ box_class.stub。"""
    value = override if override is not None else cfg["box_class"]["stub"]
    if value not in BOX_CLASSES:
        raise ValueError("箱の判定 %r は %s のどれでもない" % (value, "/".join(BOX_CLASSES)))
    return value
