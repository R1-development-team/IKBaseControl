import pytest

from runtime.box_class import classify_box
from runtime.label_config import from_raw, load


def test_stub_and_override():
    cfg = load()
    assert classify_box(cfg) == cfg["box_class"]["stub"]
    for value in ("A", "B", "C", "excluded"):
        assert classify_box(cfg, value) == value
    with pytest.raises(ValueError):
        classify_box(cfg, "D")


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
