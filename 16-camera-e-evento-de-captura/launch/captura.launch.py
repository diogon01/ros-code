"""Sistema do cap. 15 + um nó de captura por UAV (cap. 16).

    ros2 launch c16_capture captura.launch.py [uavs:=2] [fresh:=true] [out_dir:=~/capturas_c16]
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def captures(context):
    n = int(LaunchConfiguration('uavs').perform(context))
    fresh = LaunchConfiguration('fresh').perform(context).lower() == 'true'
    out_dir = LaunchConfiguration('out_dir').perform(context)
    return [Node(package='c16_capture', executable='capture', name=f'capture_uav{i + 1}',
                 output='screen',
                 parameters=[{'use_sim_time': True, 'uav': f'uav{i + 1}', 'fresh': fresh,
                              'out_dir': os.path.join(out_dir, f'uav{i + 1}')}])
            for i in range(n)]


def generate_launch_description():
    frames = os.path.join(get_package_share_directory('c15_frames'), 'launch',
                          'frames.launch.py')
    return LaunchDescription([
        DeclareLaunchArgument('uavs', default_value='2', choices=['1', '2', '3', '4']),
        DeclareLaunchArgument('fresh', default_value='true'),
        DeclareLaunchArgument('out_dir', default_value=os.path.expanduser('~/capturas_c16')),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(frames),
                                 launch_arguments={'uavs': LaunchConfiguration('uavs')}.items()),
        OpaqueFunction(function=captures),
    ])
