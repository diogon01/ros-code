"""Mundo do cap. 13 + UAVs dinâmicos + ponte + árvore de frames (cap. 15).

    ros2 launch c15_frames frames.launch.py [uavs:=2] [map_world:=true] [stamp:=odom]
        [headless:=true] [nvidia:=true]

`map_world:=false` deixa a árvore sem o elo map -> world; `stamp:=wall` faz o
nó de frames carimbar com o relógio da parede (as duas falhas do capítulo).
"""
import os
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument, ExecuteProcess,
                            LogInfo, OpaqueFunction, SetEnvironmentVariable)
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml

from c13_world.world import POSES, build_world
from c14_bridge.bridge_config import bridge_yaml, entry

NVIDIA_ENV = {
    '__NV_PRIME_RENDER_OFFLOAD': '1',
    '__GLX_VENDOR_LIBRARY_NAME': 'nvidia',
    '__EGL_VENDOR_LIBRARY_FILENAMES': '/usr/share/glvnd/egl_vendor.d/10_nvidia.json',
}


def uav_bridge(u: str) -> list:
    return [
        entry(f'/{u}/ground_truth/odom', f'/{u}/ground_truth/odom',
              'nav_msgs/msg/Odometry', 'gz.msgs.Odometry', 'GZ_TO_ROS'),
        entry(f'/{u}/gimbal/joint_states', f'/{u}/gimbal/joint_states',
              'sensor_msgs/msg/JointState', 'gz.msgs.Model', 'GZ_TO_ROS'),
        entry(f'/{u}/cmd_vel', f'/{u}/cmd_vel',
              'geometry_msgs/msg/Twist', 'gz.msgs.Twist', 'ROS_TO_GZ'),
        entry(f'/{u}/gimbal/cmd_tilt', f'/{u}/gimbal/cmd_tilt',
              'std_msgs/msg/Float64', 'gz.msgs.Double', 'ROS_TO_GZ'),
    ]


def setup(context):
    lc = lambda n: LaunchConfiguration(n).perform(context)  # noqa: E731
    share13 = get_package_share_directory('c13_world')
    share15 = get_package_share_directory('c15_frames')
    names = [f'uav{i + 1}' for i in range(int(lc('uavs')))]
    gen = tempfile.mkdtemp(prefix='c15_')

    world_path = os.path.join(gen, 'inspecao.sdf')
    with open(world_path, 'w') as f:
        f.write(build_world(os.path.join(share13, 'worlds'), 'light', '1280x853', 0))
    with open(os.path.join(share15, 'worlds', 'uav_dyn.sdf.in')) as f:
        template = f.read()

    acts = [LogInfo(msg=f'c15: {names}, arquivos em {gen}'),
            AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.join(share13, 'models'))]
    if lc('nvidia').lower() == 'true':
        acts += [SetEnvironmentVariable(k, v) for k, v in NVIDIA_ENV.items()]
    cmd = ['gz', 'sim', '-s', '-r', '-v', '2']
    if lc('headless').lower() == 'true':
        cmd.append('--headless-rendering')
    acts.append(ExecuteProcess(cmd=cmd + [world_path], name='gz_server', output='screen'))

    ents = bridge_yaml(names)
    for name, pose in zip(names, POSES):
        path = os.path.join(gen, f'{name}.sdf')
        with open(path, 'w') as f:
            f.write(template.replace('@UAV@', name).replace('@CAM_W@', '1280')
                    .replace('@CAM_H@', '853'))
        x, y, z, _r, _p, yaw = pose.split()
        acts.append(Node(package='ros_gz_sim', executable='create', name=f'spawn_{name}',
                         arguments=['-world', 'inspecao', '-file', path, '-name', name,
                                    '-x', x, '-y', y, '-z', z, '-Y', yaw], output='screen'))
        ents += uav_bridge(name)

    bpath = os.path.join(gen, 'ponte.yaml')
    with open(bpath, 'w') as f:
        yaml.safe_dump(ents, f, sort_keys=False)
    acts += [
        Node(package='ros_gz_bridge', executable='parameter_bridge', name='ponte',
             parameters=[{'config_file': bpath}], output='screen'),
        Node(package='c15_frames', executable='frames', name='frames', output='screen',
             parameters=[{'use_sim_time': True, 'uavs': names, 'stamp': lc('stamp')}]),
    ]
    if lc('map_world').lower() == 'true':
        # O mesmo elo do run_campaign_mavros.sh do TCC: map e world coincidem.
        acts.append(Node(package='tf2_ros', executable='static_transform_publisher',
                         name='map_world', output='screen',
                         arguments=['--frame-id', 'map', '--child-frame-id', 'world']))
    return acts


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('uavs', default_value='2', choices=['1', '2', '3', '4']),
        DeclareLaunchArgument('map_world', default_value='true'),
        DeclareLaunchArgument('stamp', default_value='odom', choices=['odom', 'wall']),
        DeclareLaunchArgument('headless', default_value='true'),
        DeclareLaunchArgument('nvidia', default_value='true'),
        OpaqueFunction(function=setup),
    ])
