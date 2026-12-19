"""ROS 2 ノードの、command の読み方と確認の受け答え（rclpy なしで確かめられる部分）。"""
import threading

import pytest

from runtime.node import Prompt, as_bool, as_text, parse_command


def test_parse_command():
    assert parse_command("until approach") == ["--until", "approach"]
    assert parse_command("check until return offline") == ["--check-ik", "--until", "return", "--offline"]
    assert parse_command("only lift", dummy=True) == ["--only", "lift", "--dummy-box"]
    assert parse_command("until lift dummy", dummy=True) == ["--until", "lift", "--dummy-box"]
    with pytest.raises(ValueError):
        parse_command("check")
    with pytest.raises(ValueError):
        parse_command("until approach fast")


def test_launch_values():
    assert as_text(None) == "" and as_text("until lift") == "until lift"
    assert as_bool(True) and as_bool("true") and not as_bool("false") and not as_bool(False)


def test_prompt_waits_for_answer():
    seen = []
    prompt = Prompt(lambda: seen.append(prompt.text))
    out = {}

    def ask():
        try:
            prompt("Enter で開始")
            out["result"] = "yes"
        except KeyboardInterrupt:
            out["result"] = "no"
    t = threading.Thread(target=ask)
    t.start()
    while prompt.text is None:
        pass
    assert prompt.answer(True)
    t.join(1.)
    assert out["result"] == "yes" and "Enter で開始" in seen
    assert not prompt.answer(True)  # 待っていないときは答えられない
    t = threading.Thread(target=ask)
    t.start()
    while prompt.text is None:
        pass
    prompt.answer(False)
    t.join(1.)
    assert out["result"] == "no"
