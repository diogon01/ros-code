"""SITL do cap. 18 + MAVROS 2 em /uav1/mavros (cap. 19).

    ros2 launch c19_mavros voo_mavros.launch.py [mitigations:=true] [respawn:=true]
        [streams:=true]
        (+ os argumentos do sitl.launch.py do cap. 18)

O MAVROS entra alguns segundos depois do SITL (que só abre a TCP 5760 depois de
subir). Namespace `uav1`: o nó já se chama `mavros`, então os tópicos ficam em
/uav1/mavros/... (com namespace `uav1/mavros`, seriam /uav1/mavros/mavros/...).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction,
                            RegisterEventHandler, TimerAction)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def mavros(context):
    lc = lambda n: LaunchConfiguration(n).perform(context)  # noqa: E731
    mshare = get_package_share_directory('mavros')
    params = [os.path.join(mshare, 'launch', 'apm_pluginlists.yaml'),
              os.path.join(mshare, 'launch', 'apm_config.yaml')]
    if lc('mitigations').lower() == 'true':
        params.append(os.path.join(get_package_share_directory('c19_mavros'), 'config',
                                   'mitigacoes.yaml'))
    params.append({'fcu_url': 'tcp://127.0.0.1:5760', 'gcs_url': '', 'tgt_system': 1,
                   'tgt_component': 1, 'fcu_protocol': 'v2.0', 'use_sim_time': True})
    respawn = lc('respawn').lower() == 'true'      # o porte usa respawn: se abortar, volta

    def start():
        # Respawn nosso, não o `respawn=True` do launch: o Ctrl+C do terminal chega ao
        # MAVROS antes de o launch marcar o encerramento, o MAVROS sai com 0, e o respawn
        # do launch o subia de novo (medido: launch pendurado). Aqui, só volta quem CAIU
        # (código != 0: SIGABRT, kill -9) e nunca durante o encerramento.
        node = Node(package='mavros', executable='mavros_node', namespace='uav1', output='log',
                    parameters=params)

        def on_exit(event, ctx):
            if not respawn or event.returncode == 0 or ctx.is_shutdown:
                return None
            return [LogInfo(msg=f'mavros_node caiu (código {event.returncode}); '
                                'subindo de novo em 2 s'),
                    TimerAction(period=2.0, actions=start())]
        return [node, RegisterEventHandler(OnProcessExit(target_action=node, on_exit=on_exit))]

    return [TimerAction(period=float(lc('sitl_delay')) + 3.0, actions=start())]


def generate_launch_description():
    sitl = os.path.join(get_package_share_directory('c18_sitl'), 'launch', 'sitl.launch.py')
    # Os demais argumentos do cap. 18 (sitl_bin, streams...) passam direto pela linha
    # de comando: o launch incluído enxerga as configurações do pai.
    return LaunchDescription([
        DeclareLaunchArgument('mitigations', default_value='true'),
        DeclareLaunchArgument('respawn', default_value='true'),
        DeclareLaunchArgument('sitl_delay', default_value='6.0'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(sitl),
                                 launch_arguments={'sitl_delay': LaunchConfiguration('sitl_delay')}.items()),
        OpaqueFunction(function=mavros),
    ])
