"""右手の識別と HOME を、偽のシリアルで確かめる。"""
import pytest

from robot_io.hand_link import HandLink, WrongDevice, identify
from robot_io.labeler_hand import LabelerError, LabelerHand, identify_labeler


class FakeStream:
    def __init__(self, reply):
        self.reply, self.out, self.inbox = reply, [], b""

    def write(self, data):
        self.out.append(data.decode())
        self.inbox += self.reply(data.decode()).encode()
        return len(data)

    def read(self, n):
        data, self.inbox = self.inbox, b""
        return data

    def close(self):
        pass


def board(line):
    if line == "?\n":
        return "ID,R,LABELER,2,DEADBEEF,1\n"
    name, req = line.strip().split(",")[:2]
    return "ACK,%s\nT,1,2,3\nDONE,%s,%s\n" % (req, req, name)


def test_identify_and_home():
    link = HandLink(FakeStream(board), "fake")
    hand = LabelerHand(link, identify(link, expect="right", timeout=1.))
    assert hand.identity.servo_id == 1
    hand.home(timeout=1.)
    assert hand.homed and link.stream.out[-1] == "HOME,1,1\n"


def test_v1_board_is_not_accepted():
    link = HandLink(FakeStream(lambda l: "ID,R,LABELER,1,DEADBEEF,1\n"), "fake")
    with pytest.raises(Exception):
        identify_labeler(link, timeout=.3)


def test_v1_board_is_still_identified_as_the_right_hand():
    """main は右手を「別の手のポート」と見分けるだけなので、v1 も右手として識別する。"""
    link = HandLink(FakeStream(lambda l: "ID,R,LABELER,1,DEADBEEF,1\n"), "fake")
    ident = identify(link, expect="right", timeout=.3)
    assert ident.side == "right" and ident.version == 1


def test_left_hand_is_rejected():
    link = HandLink(FakeStream(lambda l: ">state:1\n"), "fake")
    with pytest.raises(WrongDevice):
        identify(link, expect="right", timeout=1.)


def test_home_error_is_raised():
    def reply(line):
        if line == "?\n":
            return "ID,R,LABELER,2,DEADBEEF,1\n"
        return "ERR,%s,UNCALIBRATED\n" % line.split(",")[1]
    link = HandLink(FakeStream(reply), "fake")
    hand = LabelerHand(link, identify(link, timeout=1.))
    with pytest.raises(LabelerError):
        hand.home(timeout=1.)
