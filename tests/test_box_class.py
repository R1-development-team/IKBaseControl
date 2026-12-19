import random

import pytest

from runtime.box_class import classify_box
from runtime.label_config import from_raw, load
from runtime.ocr import labels_by_side


def test_stub_and_override():
    raw = load().raw
    cfg = from_raw(dict(raw, box_class=dict(stub="B")))
    assert classify_box(cfg) == "B"
    for value in ("A", "B", "C", "excluded"):
        assert classify_box(cfg, value) == value
    with pytest.raises(ValueError):
        classify_box(cfg, "D")


def test_random_stub_returns_every_class():
    cfg = from_raw(dict(load().raw, box_class=dict(stub="random")))
    rng = random.Random(0)
    seen = {classify_box(cfg, labels_by_side=[["X"], [], None, []], rng=rng) for _ in range(100)}
    assert seen == {"A", "B", "C", "excluded"}


def test_labels_by_side_keeps_the_capture_order():
    faces = [dict(face="+x", status="ok", labels=[dict(part="A1", name="紙コップ", quantity="10個")]),
             dict(face="+y", status="blank", labels=[]),
             dict(face="-x", status="failed", reason="読めない", labels=[None]),
             dict(face="-y", status="ok", labels=[dict(part="B2", name="紙コップ", quantity="5個"),
                                                  dict(part="C3", name="", quantity="1個")])]
    assert labels_by_side(faces) == [["A1 紙コップ 10個"], [], None, ["B2 紙コップ 5個", "C3 1個"]]


def test_config_rejects_bad_values():
    raw = load().raw
    for pitch in (4.9, 10.1):
        with pytest.raises(ValueError):
            from_raw(dict(raw, waist=dict(raw["waist"], pitch_deg=pitch)))
    from_raw(dict(raw, waist=dict(raw["waist"], pitch_deg=8.)))
    with pytest.raises(ValueError):
        from_raw(dict(raw, box_class=dict(stub="D")))
    with pytest.raises(ValueError):
        from_raw(dict(raw, labels=dict(raw["labels"], stack_order=["A", "A", "C"])))
