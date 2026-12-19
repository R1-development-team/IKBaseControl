"""ocr の工程: 撮った各面を SideOCR で読む。失敗した面は理由を記録して次の面へ進む。ロボットは動かさない。"""
import json
from pathlib import Path

import cv2
import numpy as np

from perception.side_ocr import SideOCR
from . import results


def load_captures(ctx):
    if getattr(ctx, "captures", None):
        return ctx.captures, Path(ctx.run_dir)
    d = results.load("inspect")
    return d["captures"], Path(d["run_dir"])


def text(reading):
    if reading is None:
        return None
    return dict(part=reading.part, name=reading.name, quantity=reading.quantity)


def label_text(label):
    """ラベル1枚の OCR の文字（品番 品名 数量）。"""
    return " ".join(v for v in (label.get("part"), label.get("name"), label.get("quantity")) if v)


def labels_by_side(faces):
    """撮った順（スピンドルを 90° ずつ送った順）の4面の、面ごとのラベルの文字の配列。

    例: [["A123 紙コップ 10個"], [], None, ["B456 紙コップ 5個"]]。
    [] はラベルのない面、None は読めなかった面（読めたラベルだけでなく、その面全体を None にする）。
    """
    out = []
    for f in faces:
        if f.get("status") == "ok":
            out.append([label_text(l) for l in f["labels"]])
        elif f.get("status") == "blank":
            out.append([])
        else:
            out.append(None)
    return out


def run_ocr(ctx):
    cfg = ctx.cfg["ocr"]
    captures, run_dir = load_captures(ctx)
    reader = SideOCR(cfg["font"], cfg["vocabulary"])
    side = ctx.cfg["perception"]["box_size_m"][0]
    faces = []
    for c in captures:
        entry = dict(face=c["face"], spindle_deg=c["spindle_deg"], image=c["image"])
        try:
            rgb = cv2.cvtColor(cv2.imread(c["image"]), cv2.COLOR_BGR2RGB)
            visible, readings, rectified, _ = reader.observe(rgb, np.asarray(c["K"]), np.asarray(c["camera_from_box"]),
                                                            c["face"], side_m=side)
            if rectified is not None:
                path = Path(c["image"]).with_name(Path(c["image"]).stem + "_rect.png")
                cv2.imwrite(str(path), cv2.cvtColor(rectified, cv2.COLOR_RGB2BGR))
                entry["rectified"] = str(path)
            if not visible:
                entry.update(status="failed", reason="面が画像に収まっていない、または隠れている")
            elif readings == ():
                entry.update(status="blank", labels=[])
            elif any(r is None for r in readings):
                entry.update(status="failed", reason="ラベルはあるが読めない", labels=[text(r) for r in readings])
            else:
                entry.update(status="ok", labels=[text(r) for r in readings])
        except Exception as exc:
            entry.update(status="failed", reason="%s: %s" % (type(exc).__name__, exc))
        faces.append(entry)
        print("[ocr] %s 面: %s %s" % (entry["face"], entry["status"],
                                     entry.get("labels") or entry.get("reason", "")))
    out = dict(faces=faces, spindle_ok=getattr(ctx, "spindle_ok", None),
               side_order=[f["face"] for f in faces], labels_by_side=labels_by_side(faces))
    print("[ocr] 面の並び %s: %s" % (out["side_order"], out["labels_by_side"]))
    (run_dir / "result.json").write_text(json.dumps(out, indent=2, ensure_ascii=False))
    print("[ocr] 結果: %s" % (run_dir / "result.json"))
    results.save("ocr", out)
