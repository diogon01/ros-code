"""Cap. 12: o cão descrito em xacro ganha uma árvore de frames.

    ros2 launch c12_robot cao.launch.py [rviz:=true] [marcha:=false]

xacro -> URDF (texto) -> parâmetro robot_description do robot_state_publisher.
A marcha publica /joint_states; o robot_state_publisher publica /tf (juntas
que se movem) e /tf_static (juntas fixas). Com marcha:=false, ninguém publica
os ângulos, e as partes móveis ficam fora da árvore.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    xacro_file = os.path.join(get_package_share_directory('c12_robot'), 'urdf', 'cao.urdf.xacro')
    descricao = ParameterValue(Command(['xacro ', xacro_file]), value_type=str)
    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='false'),
        DeclareLaunchArgument('marcha', default_value='true'),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': descricao}]),
        Node(package='c12_robot', executable='marcha',
             condition=IfCondition(LaunchConfiguration('marcha'))),
        Node(package='rviz2', executable='rviz2', condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
