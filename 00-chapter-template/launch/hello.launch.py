from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription([
        Node(package="c00_chapter_template", executable="hello",
             namespace="uav1", parameters=[{"period_s": 0.5}], output="screen"),
    ])
