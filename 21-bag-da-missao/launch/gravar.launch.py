"""A missão do cap. 20 com o gravador dentro do launch (cap. 21).

    ros2 launch c21_bag gravar.launch.py [bags:=~/bags_c21] [lista:=<yaml>]
        (+ os argumentos do missao.launch.py: z_max, out_dir, sitl_bin...)

O gravador sobe junto com o resto e para junto com o resto: quando a missão
termina, o launch encerra todos com SIGINT, e o gravador fecha o mcap.
"""
import os
import time

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, LogInfo, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

from c21_bag.gravacao import load, record_cmd


def recorder(context):
    lc = lambda n: os.path.expanduser(LaunchConfiguration(n).perform(context))  # noqa: E731
    topics, actions = load(lc('lista'))
    out = os.path.join(lc('bags'), time.strftime('missao_%Y%m%d-%H%M%S'))
    os.makedirs(lc('bags'), exist_ok=True)
    return [LogInfo(msg=f'gravando em {out}'),
            # Prazo generoso antes do SIGTERM: o gravador esvazia o cache antes de fechar.
            ExecuteProcess(cmd=record_cmd(out, topics, actions), name='gravador',
                           output='screen', sigterm_timeout='20')]


def generate_launch_description():
    share = get_package_share_directory('c21_bag')
    mission = os.path.join(get_package_share_directory('c20_mission'), 'launch',
                           'missao.launch.py')
    return LaunchDescription([
        DeclareLaunchArgument('bags', default_value=os.path.expanduser('~/bags_c21')),
        DeclareLaunchArgument('lista', default_value=os.path.join(share, 'config',
                                                                  'gravacao.yaml')),
        OpaqueFunction(function=recorder),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(mission)),
    ])
