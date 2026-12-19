"""入口: excluded では何も開かない、工程の並び、--check-ik --offline が実機なしで終わる。"""
import pytest

from runtime import run_label


def test_stage_order():
    assert run_label.stages_until("label_take") == ("posture", "label_detect", "label_take")


def test_excluded_opens_nothing(monkeypatch, tmp_path):
    import robot_io.g1_bridge as bridge
    monkeypatch.setattr(bridge, "open_sdk", lambda *a: pytest.fail("DDS を開いた"))
    monkeypatch.setattr(run_label.results, "run_dir", lambda: tmp_path)
    assert run_label.main(["--until", "label_attach", "--box-class", "excluded"]) == 0
    assert '"done": []' in (tmp_path / "result.json").read_text()


@pytest.mark.slow
def test_check_ik_offline_runs(capsys):
    code = run_label.main(["--check-ik", "--offline", "--only", "label_take", "--box-class", "B"])
    out = capsys.readouterr().out
    assert "山 B" in out and code in (0, 1)
