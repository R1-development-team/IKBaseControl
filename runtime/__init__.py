"""工程の進行、設定、CLI。

numpy より先に読み込まれるので、ここで行列計算のスレッドを1本にする。OpenBLAS などが全コアで
スレッドを回すと、rt/lowstate を受け取る Python のスレッドに CPU が回らず、状態の途切れで止まるため。
"""
import os
import sys

for _key in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS"):
    os.environ.setdefault(_key, "1")
sys.setswitchinterval(.001)  # 計算中でも受信と指令のスレッドに早く切り替える
