"""ik_base_control のシーケンスのノードを起動する。

  ros2 launch ik_base_control sequence.launch.py                       # 起動して ~/command を待つ
  ros2 launch ik_base_control sequence.launch.py run:="until approach"  # 起動してすぐ動かす
  ros2 launch ik_base_control sequence.launch.py dummy_box:=true run:="until lift"

カメラ（realsense2_camera）と G1 の DDS は別に動かしておく。
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    args = [
        DeclareLaunchArgument("config", default_value="", description="config/sequence.yaml のパス（空なら既定）"),
        DeclareLaunchArgument("run", default_value="", description="起動してすぐ動かす工程（例: 'until approach'）"),
        DeclareLaunchArgument("dummy_box", default_value="false", description="ダミーの箱で試す"),
    ]
    node = Node(
        package="ik_base_control",
        executable="sequence_node",
        name="ik_base_control",
        output="screen",
        emulate_tty=True,
        parameters=[{
            "config": LaunchConfiguration("config"),
            "run": LaunchConfiguration("run"),
            "dummy_box": LaunchConfiguration("dummy_box"),
        }],
    )
    return LaunchDescription(args + [node])
