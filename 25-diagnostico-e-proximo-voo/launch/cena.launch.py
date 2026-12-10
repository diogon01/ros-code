"""A cena do cap. 25: um publicador e dois assinantes; a captura assina RELIABLE.

    ros2 launch c25_diag cena.launch.py [captura_confiavel:=false]
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    conf = ParameterValue(LaunchConfiguration('captura_confiavel'), value_type=bool)
    return LaunchDescription([
        DeclareLaunchArgument('captura_confiavel', default_value='true'),
        Node(package='c25_diag', executable='publicador', name='publicador', output='screen'),
        Node(package='c25_diag', executable='assinante', name='registro', output='screen',
             parameters=[{'nome': 'registro', 'confiavel': False}]),
        Node(package='c25_diag', executable='assinante', name='captura', output='screen',
             parameters=[{'nome': 'captura', 'confiavel': conf}]),
    ])
