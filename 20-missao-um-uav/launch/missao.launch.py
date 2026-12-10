"""Um launch, um UAV, um setor varrido (cap. 20).

    ros2 launch c20_mission missao.launch.py [out_dir:=~/capturas_c20] [z_max:=25.0]
        (+ os argumentos dos caps. 18 e 19: sitl_bin, ardupilot_gazebo, streams...)

Sobe o mundo com o UAV do capítulo (template em worlds/uav_ardu.sdf.in), o SITL e
o MAVROS (cap. 19, que inclui o 18), uma ponte para câmera, odometria e junta,
a árvore de frames do cap. 15, o nó de captura do cap. 16 e a missão. Quando a
missão termina, o launch inteiro encerra.
"""
import os
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, IncludeLaunchDescription, LogInfo,
                            OpaqueFunction, RegisterEventHandler)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml

from c14_bridge.bridge_config import entry

UAV = 'uav1'
MODEL = 'c20_uav1'
MODEL_CONFIG = '''<?xml version="1.0"?>
<model><name>{name}</name><version>1.0</version><sdf version="1.9">model.sdf</sdf>
<description>UAV do cap. 20 (gerado pelo launch)</description></model>
'''


def setup(context):
    lc = lambda n: os.path.expanduser(LaunchConfiguration(n).perform(context))  # noqa: E731
    share = get_package_share_directory('c20_mission')
    gen = tempfile.mkdtemp(prefix='c20_')
    mdir = os.path.join(gen, 'models', MODEL)
    os.makedirs(mdir)
    with open(os.path.join(share, 'worlds', 'uav_ardu.sdf.in')) as f:
        sdf = f.read().replace('@UAV@', UAV)
    with open(os.path.join(mdir, 'model.sdf'), 'w') as f:
        f.write(sdf)
    with open(os.path.join(mdir, 'model.config'), 'w') as f:
        f.write(MODEL_CONFIG.format(name=MODEL))
    # O cap. 18 já põe o /clock na ponte dele; esta leva o resto, no sentido gz -> ROS.
    bridge = [
        entry(f'/{UAV}/camera/image_raw', f'/{UAV}/camera/image_raw', 'sensor_msgs/msg/Image',
              'gz.msgs.Image', 'GZ_TO_ROS'),
        entry(f'/{UAV}/camera/camera_info', f'/{UAV}/camera/camera_info',
              'sensor_msgs/msg/CameraInfo', 'gz.msgs.CameraInfo', 'GZ_TO_ROS'),
        entry(f'/{UAV}/ground_truth/odom', f'/{UAV}/ground_truth/odom', 'nav_msgs/msg/Odometry',
              'gz.msgs.Odometry', 'GZ_TO_ROS'),
        entry(f'/{UAV}/gimbal/joint_states', f'/{UAV}/gimbal/joint_states',
              'sensor_msgs/msg/JointState', 'gz.msgs.Model', 'GZ_TO_ROS'),
    ]
    bpath = os.path.join(gen, 'ponte_c20.yaml')
    with open(bpath, 'w') as f:
        yaml.safe_dump(bridge, f, sort_keys=False)

    voo = os.path.join(get_package_share_directory('c19_mavros'), 'launch', 'voo_mavros.launch.py')
    sim = {'use_sim_time': True}
    mission = Node(package='c20_mission', executable='mission', name='scan_agent', output='screen',
                   parameters=[sim, {'uav': UAV, 'backend': 'mavros', 'capture': True,
                                     'goto_timeout_s': 40.0, 'z_min': float(lc('z_min')),
                                     'z_max': float(lc('z_max'))}])
    return [
        LogInfo(msg=f'c20: modelo e ponte em {gen}'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(voo), launch_arguments={
            'uav_model': MODEL, 'extra_resource': os.path.join(gen, 'models')}.items()),
        Node(package='ros_gz_bridge', executable='parameter_bridge', name='ponte_c20',
             parameters=[{'config_file': bpath}], output='screen'),
        Node(package='c15_frames', executable='frames', name='frames', output='screen',
             parameters=[sim, {'uavs': [UAV], 'stamp': 'odom'}]),
        Node(package='tf2_ros', executable='static_transform_publisher', name='map_world',
             arguments=['--frame-id', 'map', '--child-frame-id', 'world']),
        Node(package='c16_capture', executable='capture', name=f'capture_{UAV}', output='screen',
             parameters=[sim, {'uav': UAV, 'fresh': True, 'mission_id': 'c20',
                               'out_dir': os.path.join(lc('out_dir'), UAV)}]),
        mission,
        RegisterEventHandler(OnProcessExit(target_action=mission, on_exit=[
            LogInfo(msg='c20: missão terminou; encerrando o launch'),
            EmitEvent(event=Shutdown(reason='missão terminou'))])),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('out_dir', default_value=os.path.expanduser('~/capturas_c20')),
        DeclareLaunchArgument('z_min', default_value='20.0'),
        DeclareLaunchArgument('z_max', default_value='25.0'),
        OpaqueFunction(function=setup),
    ])
