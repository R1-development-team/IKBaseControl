"""ROS 2（Foxy）の ament_python パッケージ ik_base_control。

Python のパッケージ（controller / perception / robot_io / runtime / ik_base_control）はリポジトリの直下のまま。
設定とアセットは share/ik_base_control に入れる（ik_base_control/paths.py が探す）。
"""
from glob import glob
import os

from setuptools import setup

PACKAGE = "ik_base_control"


def tree(top):
    """top 以下のファイルを、ディレクトリの形のまま share/ik_base_control/ に入れる。"""
    out = []
    for root, _, files in os.walk(top):
        if files:
            out.append(("share/%s/%s" % (PACKAGE, root), [os.path.join(root, f) for f in sorted(files)]))
    return out

setup(
    name=PACKAGE,
    version="0.1.0",
    packages=["ik_base_control", "controller", "perception", "robot_io", "runtime"],
    package_data={"perception": ["*.so"]},
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + PACKAGE]),
        ("share/" + PACKAGE, ["package.xml"]),
        ("share/" + PACKAGE + "/config", glob("config/*.yaml")),
        ("share/" + PACKAGE + "/launch", glob("launch/*.launch.py")),
    ] + tree("assets"),
    install_requires=["setuptools"],
    zip_safe=False,
    maintainer="fykey",
    maintainer_email="fykey.forwork@gmail.com",
    description="G1 IK box inspection sequence",
    license="BSD-3-Clause",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "sequence_node = runtime.node:main",
            "run_g1 = runtime.run_g1:main",
        ],
    },
)
