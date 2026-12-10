"""Mundo do cap. 13 + ponte ros_gz + UAVs inseridos com ros_gz_sim create (cap. 14).

    ros2 launch c14_bridge ponte.launch.py [uavs:=1] [cam:=1280x853] [lazy:=true]
        [rtf:=1.0] [bridge:=true] [headless:=true] [nvidia:=true]

O mundo sobe vazio de UAVs; cada UAV entra pelo serviço de criação do Gazebo,
como no porte (exp7_stack.launch.py). O YAML da ponte é gerado aqui, com uma
entrada por tópico, a partir da mesma lista de UAVs.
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

from c13_world.world import POSES, build_uav, build_world
from c14_bridge.bridge_config import bridge_yaml

NVIDIA_ENV = {
    '__NV_PRIME_RENDER_OFFLOAD': '1',
    '__GLX_VENDOR_LIBRARY_NAME': 'nvidia',
    '__EGL_VENDOR_LIBRARY_FILENAMES': '/usr/share/glvnd/egl_vendor.d/10_nvidia.json',
}


def setup(context):
    lc = lambda n: LaunchConfiguration(n).perform(context)  # noqa: E731
    share13 = get_package_share_directory('c13_world')
    worlds = os.path.join(share13, 'worlds')
    n, cam, rtf = int(lc('uavs')), lc('cam'), float(lc('rtf'))
    names = [f'uav{i + 1}' for i in range(n)]
    gen = tempfile.mkdtemp(prefix='c14_')

    world = build_world(worlds, 'light', cam, 0).replace(
        '<real_time_factor>1.0</real_time_factor>',
        f'<real_time_factor>{rtf}</real_time_factor>')
    world_path = os.path.join(gen, 'inspecao.sdf')
    with open(world_path, 'w') as f:
        f.write(world)

    acts = [LogInfo(msg=f'c14: {n} UAV(s), câmera {cam}, rtf {rtf}, arquivos em {gen}'),
            AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.join(share13, 'models'))]
    if lc('nvidia').lower() == 'true':
        acts += [SetEnvironmentVariable(k, v) for k, v in NVIDIA_ENV.items()]
    cmd = ['gz', 'sim', '-s', '-r', '-v', '2']
    if lc('headless').lower() == 'true':
        cmd.append('--headless-rendering')
    acts.append(ExecuteProcess(cmd=cmd + [world_path], name='gz_server', output='screen'))

    # Cada UAV: um arquivo SDF e um `create`, com nome e pose.
    for name, pose in zip(names, POSES):
        path = os.path.join(gen, f'{name}.sdf')
        with open(path, 'w') as f:
            f.write(build_uav(worlds, name, cam))
        x, y, z, _r, _p, yaw = pose.split()
        acts.append(Node(package='ros_gz_sim', executable='create', name=f'spawn_{name}',
                         arguments=['-world', 'inspecao', '-file', path, '-name', name,
                                    '-x', x, '-y', y, '-z', z, '-Y', yaw],
                         output='screen'))

    if lc('bridge').lower() == 'true':
        bpath = os.path.join(gen, 'ponte.yaml')
        with open(bpath, 'w') as f:
            yaml.safe_dump(bridge_yaml(names, lc('lazy').lower() == 'true'), f, sort_keys=False)
        acts.append(Node(package='ros_gz_bridge', executable='parameter_bridge', name='ponte',
                         parameters=[{'config_file': bpath}], output='screen'))
    return acts


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('uavs', default_value='1', choices=['1', '2', '3', '4']),
        DeclareLaunchArgument('cam', default_value='1280x853'),
        DeclareLaunchArgument('lazy', default_value='true'),
        DeclareLaunchArgument('rtf', default_value='1.0'),
        DeclareLaunchArgument('bridge', default_value='true'),
        DeclareLaunchArgument('headless', default_value='true'),
        DeclareLaunchArgument('nvidia', default_value='true'),
        OpaqueFunction(function=setup),
    ])
