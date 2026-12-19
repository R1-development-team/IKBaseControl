"""重い計画（approach の経路と干渉の確認、提示の IK、荷札貼りの右手の経路）を別プロセスで解く。候補は並列に解く。

同じプロセスで解くと、scipy / numpy の計算が GIL を長く握り、rt/lowstate を受け取るスレッドが
100 ms 以上止まって G1Bridge が fault になる（計測で最大 114 ms）。別プロセスなら止まらない。
DDS のスレッドがあるので fork ではなく spawn で起こす。
"""
import multiprocessing
import os
from concurrent.futures import ProcessPoolExecutor

_POOL = None


def _ready(label_raw=None):
    if label_raw is not None:  # 荷札貼り（runtime/run_label.py）: 右手の IK の一様サンプルの表を作っておく
        import numpy as np
        from . import plans
        plans.ik(label_raw).seeds(np.eye(4))
        return True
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


def start(label_raw=None):
    """arm_sdk を握る前に、計画用のプロセスを起こして import を済ませる。荷札貼りは labeling.yaml の dict を渡す。"""
    futures = [pool().submit(_ready, label_raw) for _ in range(workers())]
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
