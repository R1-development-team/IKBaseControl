"""重い計画（approach の経路と干渉の確認、提示の IK）を別プロセスで解く。approach の候補は並列に解く。

同じプロセスで解くと、scipy / numpy の計算が GIL を長く握り、rt/lowstate を受け取るスレッドが
100 ms 以上止まって G1Bridge が fault になる（計測で最大 114 ms）。別プロセスなら止まらない。
DDS のスレッドがあるので fork ではなく spawn で起こす。
"""
import multiprocessing
import os
from concurrent.futures import ProcessPoolExecutor

_POOL = None


def _ready():
    import controller.pick  # noqa: F401
    import controller.present  # noqa: F401
    controller.pick.arm_shape()
    controller.pick.arm_shape(.04)
    return True


def workers():
    """主プロセス（DDS の受信）に 1 コアを残す。"""
    return max(1, min(8, (os.cpu_count() or 2) - 1))


def pool():
    global _POOL
    if _POOL is None:
        _POOL = ProcessPoolExecutor(workers(), mp_context=multiprocessing.get_context("spawn"))
    return _POOL


def start():
    """arm_sdk を握る前に、計画用のプロセスを起こして import を済ませる。"""
    futures = [pool().submit(_ready) for _ in range(workers())]
    return all(f.result() for f in futures)


def map(fn, items):
    return list(pool().map(fn, items))


def call(fn, *args, **kwargs):
    return pool().submit(fn, *args, **kwargs).result()


def stop():
    global _POOL
    if _POOL is not None:
        _POOL.shutdown(wait=True)  # 計画は終わっているので、すぐ終わる（wait=False だと 3.8 で終了時に例外が出る）
        _POOL = None
