"""左手の吸着ハンド（ESP32）を、裏のスレッドで読み続けながら使う。

SuctionHand は「poll を頻繁に呼ぶ」前提なので、ここで 100 Hz で呼ぶ。
スピンドルを回す工程は、pause() してから自分で poll する。
"""
from threading import Event, RLock, Thread
import time

from robot_io.hand_link import LEFT, identify, open_serial
from robot_io.spindle_encoder import MAX_GAP_S
from robot_io.suction_hand import SuctionHand


class HandService:
    def __init__(self, cfg, link=None):
        self.link = link or open_serial(cfg["port"])
        if link is None:
            identify(self.link, expect=LEFT)
        self.hand = SuctionHand(self.link, telemetry_timeout=MAX_GAP_S, require_counts=True,
                                encoder_sign=cfg.get("encoder_sign", 1))
        self.lock = RLock()
        self._paused, self._stop = Event(), Event()
        self.error = None
        self._worker = Thread(target=self._run, name="hand-poll", daemon=True)
        self._worker.start()

    def _run(self):
        while not self._stop.is_set():
            if not self._paused.is_set():
                try:
                    with self.lock:
                        self.hand.poll()
                except Exception as exc:
                    self.error = str(exc)
            time.sleep(.01)

    def pause(self, paused=True):
        (self._paused.set if paused else self._paused.clear)()

    def status(self):
        with self.lock:
            return self.hand.status()

    def suction(self, on, timeout=2.):
        """ポンプを ON/OFF し、ESP32 の報告で確認する。"""
        with self.lock:
            req = self.hand.request_suction(on)
        deadline = time.monotonic() + timeout
        while not req.done:
            if time.monotonic() > deadline:
                raise RuntimeError("ポンプの %s が確認できない" % ("ON" if on else "OFF"))
            time.sleep(.01)
        if not req.ok:
            raise RuntimeError("ポンプの %s に失敗: %s" % ("ON" if on else "OFF", req.result))
        status = self.status()
        print("[hand] ポンプ %s（報告 %s、電流 %s A）" % ("ON" if on else "OFF", status.pump_reported,
                                                    status.current_avg_a))

    def wait_ready(self, timeout=3.):
        deadline = time.monotonic() + timeout
        while self.status().link != "ok":
            if time.monotonic() > deadline:
                raise RuntimeError("吸着ハンドの報告が届かない（%s）" % (self.error or self.status().link))
            time.sleep(.02)

    def close(self, release=True):
        """release=False なら、ポンプは ON のまま残す（箱を持ったまま止まるとき、落とさないため）。"""
        self._stop.set()
        self._worker.join(.5)
        try:
            with self.lock:
                if release and self.hand.pump_requested == "on":
                    self.hand.request_suction(False)
        finally:
            self.link.close()
