"""工程の結果を runs/latest/<stage>.json に保存し、次の工程を単独で動かすときに読む。"""
import json
from pathlib import Path
import time

import numpy as np


LATEST = Path(__file__).resolve().parents[1] / "runs/latest"


def save(stage, data, root=LATEST):
    root.mkdir(parents=True, exist_ok=True)
    data = dict(data, stage=stage, saved_at=time.strftime("%Y-%m-%dT%H:%M:%S"))
    path = root / ("%s.json" % stage)
    path.write_text(json.dumps(data, indent=2, ensure_ascii=False,
                               default=lambda x: x.tolist() if isinstance(x, np.ndarray) else str(x)))
    print("[%s] 結果を保存: %s" % (stage, path))
    return path


def load(stage, root=LATEST):
    path = root / ("%s.json" % stage)
    if not path.exists():
        raise RuntimeError("%s がない。先に %s の工程を動かす" % (path, stage))
    data = json.loads(path.read_text())
    print("[%s] %s（%s）の結果を使う" % (stage, path, data["saved_at"]))
    return data


def save_box(box, T_torso_pelvis, **extra):
    """箱は pelvis（固定基部）座標でも保存する。後の工程で腰の角度が変わっていても使えるように。"""
    T_pelvis_box = np.linalg.inv(T_torso_pelvis) @ box.T
    return save("detect", dict(T_pelvis_box=T_pelvis_box, T_torso_box=box.T, T_torso_pelvis=T_torso_pelvis,
                               size_m=box.size, desk_gap_m=box.desk_gap, **extra))


def load_box():
    """(T_pelvis_box, size_m) を返す。"""
    d = load("detect")
    return np.array(d["T_pelvis_box"]), np.array(d["size_m"])
