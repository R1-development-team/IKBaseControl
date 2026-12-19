"""設定・アセット・実行結果の場所。

ソースのまま動かす（リポジトリから直接、または colcon build --symlink-install）ときはリポジトリの中、
colcon build でインストールしたときは share/ik_base_control を使う。実行結果（runs/）は、ソースのときは
リポジトリの runs/、インストールしたときは ~/.ros/ik_base_control/runs/（環境変数 IKBC_RUNS_DIR で変えられる）。
"""
import os
from pathlib import Path

PACKAGE = "ik_base_control"
_SOURCE = Path(__file__).resolve().parents[1]


def _from_source():
    return (_SOURCE / "config" / "sequence.yaml").exists()


def share():
    if _from_source():
        return _SOURCE
    from ament_index_python.packages import get_package_share_directory
    return Path(get_package_share_directory(PACKAGE))


def runs():
    if os.environ.get("IKBC_RUNS_DIR"):
        return Path(os.environ["IKBC_RUNS_DIR"])
    if _from_source():
        return _SOURCE / "runs"
    return Path.home() / ".ros" / PACKAGE / "runs"
