"""右手の荷札ハンド（labeler_hand_esp32 v2）。識別と HOME（カム 45°）だけを扱う。PRESS と EJECT は送らない。

プロトコル（box_picking_R1 docs/right_hand/HHT3_Right_Hand.md §6）: ASCII、カンマ区切り、末尾 LF。
`HOME,<req>,<sid>` に対して `ACK,<req>` は受付だけで、`DONE,<req>,HOME` が完了。`ERR,<req>,...` は失敗。
途中に周期計測の `T` 行が入る。PC 側のタイムアウトは動作の停止を意味しないので、自動で再送しない。
"""
import time

from .hand_link import LinkError, RIGHT, identify, open_serial


class LabelerError(RuntimeError):
    pass


FIRMWARE = 2  # HOME と DONE を持つ labeler_hand_esp32 v2


def identify_labeler(link, timeout=3.0):
    """右手の荷札ハンドを識別する。v1 のファーム（HOME がない）は拒否する。"""
    ident = identify(link, expect=RIGHT, timeout=timeout)
    if ident.version != FIRMWARE:
        raise LinkError("右手のファームが v%s（v%d が必要）" % (ident.version, FIRMWARE))
    return ident


class LabelerHand:
    def __init__(self, link, identity):
        self.link, self.identity = link, identity
        self._req = 0
        self.homed = False

    @classmethod
    def open(cls, port, timeout=3.0, record=None):
        link = open_serial(port, record=record)
        try:
            return cls(link, identify_labeler(link, timeout=timeout))
        except Exception:
            link.close()
            raise

    def _command(self, name, *args, expect, timeout):
        self._req = self._req % 9999 + 1
        req = self._req
        self.link.write(",".join([name, str(req), str(self.identity.servo_id)] + [str(a) for a in args]) + "\n")
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            for line in self.link.read_lines():
                fields = line.split(",")
                if len(fields) >= 2 and fields[1] == str(req):
                    if fields[0] == "DONE" and fields[2:3] == [expect]:
                        return fields
                    if fields[0] == "ERR":
                        raise LabelerError("右手が %s を拒否: %s" % (name, line))
            time.sleep(.005)
        raise LabelerError("右手の %s が %.0f 秒で終わらない（動作中の可能性がある。再送しない）" % (name, timeout))

    def home(self, timeout=8.0):
        """保存済みの 45° に駆動して保持する。周りが空いている姿勢で呼ぶ。"""
        self._command("HOME", expect="HOME", timeout=timeout)
        self.homed = True

    def close(self):
        self.link.close()


__all__ = ("LabelerHand", "LabelerError", "LinkError")
