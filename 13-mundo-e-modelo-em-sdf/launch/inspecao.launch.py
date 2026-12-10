"""Sobe o mundo de inspeção no Gazebo Jetty (cap. 13).

    ros2 launch c13_world inspecao.launch.py [rig:=light|full] [cam:=1280x853]
        [uavs:=1] [headless:=true] [nvidia:=true]

rig    -> malha da plataforma: light (~18k triângulos) ou full (~58k).
cam    -> resolução da câmera, LARGURAxALTURA. A do TCC era 5472x3648 (20 MP).
uavs   -> quantos UAVs com câmera (1 a 4), um por face, a 20 m dela.
headless -> renderiza sem janela (EGL); a GUI do Gazebo não sobe.
nvidia -> força a placa NVIDIA num notebook híbrido (PRIME), como o porte faz.
"""
import os
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument, ExecuteProcess,
                            LogInfo, OpaqueFunction, SetEnvironmentVariable)
from launch.substitutions import LaunchConfiguration

from c13_world.world import RIGS, build_world

NVIDIA_ENV = {   # mesmo conjunto do exp7_stack.launch.py do porte
    '__NV_PRIME_RENDER_OFFLOAD': '1',
    '__GLX_VENDOR_LIBRARY_NAME': 'nvidia',
    '__EGL_VENDOR_LIBRARY_FILENAMES': '/usr/share/glvnd/egl_vendor.d/10_nvidia.json',
}


def setup(context):
    lc = lambda n: LaunchConfiguration(n).perform(context)  # noqa: E731
    share = get_package_share_directory('c13_world')
    rig, cam, n = lc('rig'), lc('cam'), int(lc('uavs'))
    headless = lc('headless').lower() == 'true'
    world = build_world(os.path.join(share, 'worlds'), rig, cam, n)
    path = os.path.join(tempfile.mkdtemp(prefix='c13_'), 'inspecao.sdf')
    with open(path, 'w') as f:
        f.write(world)

    acts = [
        LogInfo(msg=f'mundo {path}: {RIGS[rig]}, {n} UAV(s), câmera {cam}'),
        # Sem isto, model://oil_rig_benkos não é encontrado.
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.join(share, 'models')),
    ]
    if lc('nvidia').lower() == 'true':
        acts += [SetEnvironmentVariable(k, v) for k, v in NVIDIA_ENV.items()]
    cmd = ['gz', 'sim', '-s', '-r', '-v', '2']
    if headless:
        cmd.append('--headless-rendering')
    acts.append(ExecuteProcess(cmd=cmd + [path], name='gz_server', output='screen'))
    if not headless:
        acts.append(ExecuteProcess(cmd=['gz', 'sim', '-g', '-v', '2'], name='gz_gui',
                                   output='log'))
    return acts


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('rig', default_value='light', choices=list(RIGS)),
        DeclareLaunchArgument('cam', default_value='1280x853'),
        DeclareLaunchArgument('uavs', default_value='1', choices=['1', '2', '3', '4']),
        DeclareLaunchArgument('headless', default_value='true'),
        DeclareLaunchArgument('nvidia', default_value='true'),
        OpaqueFunction(function=setup),
    ])
