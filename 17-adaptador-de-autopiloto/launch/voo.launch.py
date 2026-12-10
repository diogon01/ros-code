"""Sistema do cap. 16 (1 UAV, captura) + agente de varredura sobre o veículo (cap. 17).

    ros2 launch c17_vehicle voo.launch.py [backend:=gz] [capture:=true]
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    captura = os.path.join(get_package_share_directory('c16_capture'), 'launch',
                           'captura.launch.py')
    backend, capture = LaunchConfiguration('backend'), LaunchConfiguration('capture')
    return LaunchDescription([
        DeclareLaunchArgument('backend', default_value='gz', choices=['gz', 'kinematic']),
        DeclareLaunchArgument('capture', default_value='true'),
        DeclareLaunchArgument('out_dir', default_value=os.path.expanduser('~/capturas_c17')),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(captura),
                                 launch_arguments={'uavs': '1',
                                                   'out_dir': LaunchConfiguration('out_dir')}.items(),
                                 condition=IfCondition(PythonExpression(["'", backend, "' == 'gz'"]))),
        Node(package='c17_vehicle', executable='scan_agent', name='scan_agent', output='screen',
             namespace='uav1',
             parameters=[{'use_sim_time': PythonExpression(["'", backend, "' == 'gz'"]),
                          'backend': backend, 'uav': 'uav1',
                          'capture': PythonExpression(["'", capture, "'.lower() == 'true'"])}]),
    ])
