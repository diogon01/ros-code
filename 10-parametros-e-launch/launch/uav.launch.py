"""Sobe um UAV simulado e manda uma varredura (cap. 10).

    ros2 launch c10_bringup uav.launch.py [ns:=uav1] [gate:=pronto|tempo]
        [server_delay:=0.0] [rows:=3] [cols:=4] [ready_timeout:=15.0]

gate:=tempo   -> a missão sobe 2 s depois, confiando no relógio (o jeito frágil).
gate:=pronto  -> a missão só sobe se o wait_ready sair com 0.
server_delay  -> atrasa a subida do scan_server, para simular um processo lento.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, LogInfo, OpaqueFunction,
                            RegisterEventHandler, TimerAction)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def setup(context):
    ns = LaunchConfiguration('ns').perform(context)
    gate = LaunchConfiguration('gate').perform(context)
    delay = float(LaunchConfiguration('server_delay').perform(context))
    rows = LaunchConfiguration('rows').perform(context)
    cols = LaunchConfiguration('cols').perform(context)
    ready_timeout = float(LaunchConfiguration('ready_timeout').perform(context))
    params = os.path.join(get_package_share_directory('c10_bringup'), 'config', 'uav.yaml')

    # namespace=ns, e não name='uav1/scan_server': o nó já tem nome próprio.
    goto = Node(package='c07_services', executable='goto_server', namespace=ns,
                parameters=[params], output='screen')
    scan = Node(package='c09_actions', executable='scan_server', namespace=ns,
                parameters=[params], output='screen')
    mission = Node(package='c09_actions', executable='scan_client', namespace=ns,
                   arguments=[rows, cols], output='screen')

    acts = [goto, TimerAction(period=delay, actions=[scan])]

    if gate == 'tempo':
        acts.append(TimerAction(period=2.0, actions=[mission]))
    else:
        ready = Node(package='c10_bringup', executable='wait_ready', namespace=ns,
                     parameters=[{'timeout_s': ready_timeout}], output='screen')

        def after_ready(event, _context):
            if event.returncode == 0:
                return [mission]
            return [LogInfo(msg='UAV não ficou pronto: missão cancelada'),
                    EmitEvent(event=Shutdown(reason='prontidão não confirmada'))]

        acts += [ready, RegisterEventHandler(OnProcessExit(target_action=ready,
                                                           on_exit=after_ready))]

    # Fim da missão (qualquer desfecho) encerra o sistema.
    acts.append(RegisterEventHandler(OnProcessExit(
        target_action=mission,
        on_exit=[LogInfo(msg='missão terminou: encerrando'),
                 EmitEvent(event=Shutdown(reason='missão terminou'))])))
    return acts


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('ns', default_value='uav1'),
        DeclareLaunchArgument('gate', default_value='pronto',
                              description='pronto (confirma) ou tempo (espera 2 s)'),
        DeclareLaunchArgument('server_delay', default_value='0.0',
                              description='s até subir o scan_server'),
        DeclareLaunchArgument('rows', default_value='3'),
        DeclareLaunchArgument('cols', default_value='4'),
        DeclareLaunchArgument('ready_timeout', default_value='15.0',
                              description='s para confirmar a prontidão'),
        OpaqueFunction(function=setup),
    ])
