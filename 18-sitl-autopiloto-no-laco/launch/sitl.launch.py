"""Gazebo + ArduCopter SITL, sem MAVROS ainda (cap. 18).

    ros2 launch c18_sitl sitl.launch.py [sitl_bin:=...] [ardupilot_gazebo:=...]
        [rig:=light] [headless:=true] [nvidia:=true] [run_dir:=~/.ros/c18_sitl]
        [streams:=true] [uav_model:=iris_with_gimbal] [extra_resource:=]

Sobe o mundo do cap. 13 com um iris do ardupilot_gazebo, a ponte do /clock e,
alguns segundos depois, o SITL (protocolo JSON, lock-step) com a EEPROM limpa
(-w). O SITL fica esperando alguém conectar na TCP 5760: a sonda deste
capítulo ou o MAVROS do próximo.
"""
import os
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument, ExecuteProcess,
                            LogInfo, OpaqueFunction, SetEnvironmentVariable, Shutdown,
                            TimerAction)
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml

from c14_bridge.bridge_config import entry
from c18_sitl.world import build_sitl_world

NVIDIA_ENV = {
    '__NV_PRIME_RENDER_OFFLOAD': '1',
    '__GLX_VENDOR_LIBRARY_NAME': 'nvidia',
    '__EGL_VENDOR_LIBRARY_FILENAMES': '/usr/share/glvnd/egl_vendor.d/10_nvidia.json',
}
# Casa padrão do SITL do ArduPilot (a mesma do iris_runway do ardupilot_gazebo).
HOME = '-35.363261,149.165230,584,90'


def setup(context):
    lc = lambda n: os.path.expanduser(LaunchConfiguration(n).perform(context))  # noqa: E731
    sitl_bin, apgz, run_dir = lc('sitl_bin'), lc('ardupilot_gazebo'), lc('run_dir')
    missing = [p for p in (sitl_bin, os.path.join(apgz, 'build', 'libArduPilotPlugin.so'),
                           os.path.join(apgz, 'config', 'gazebo-iris-gimbal.parm'))
               if not os.path.exists(p)]
    if missing:
        return [LogInfo(msg=f'c18: não encontrado: {", ".join(missing)} '
                            '(veja scripts/get_sitl.sh e o README)'),
                Shutdown(reason='dependência do SITL ausente')]

    share13 = get_package_share_directory('c13_world')
    share = get_package_share_directory('c18_sitl')
    gen = tempfile.mkdtemp(prefix='c18_')
    world_path = os.path.join(gen, 'inspecao_sitl.sdf')
    with open(world_path, 'w') as f:
        f.write(build_sitl_world(os.path.join(share13, 'worlds'), lc('rig'),
                                 model=lc('uav_model')))
    bpath = os.path.join(gen, 'ponte.yaml')
    with open(bpath, 'w') as f:
        yaml.safe_dump([entry('/clock', '/clock', 'rosgraph_msgs/msg/Clock', 'gz.msgs.Clock',
                              'GZ_TO_ROS')], f, sort_keys=False)
    os.makedirs(run_dir, exist_ok=True)

    acts = [LogInfo(msg=f'c18: mundo e ponte em {gen}; SITL {sitl_bin}; EEPROM em {run_dir}'),
            AppendEnvironmentVariable('GZ_SIM_SYSTEM_PLUGIN_PATH', os.path.join(apgz, 'build')),
            AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.join(apgz, 'models')),
            AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.join(share13, 'models'))]
    if lc('extra_resource'):                       # modelos gerados por outro launch (cap. 20)
        acts.append(AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', lc('extra_resource')))
    if lc('nvidia').lower() == 'true':
        acts += [SetEnvironmentVariable(k, v) for k, v in NVIDIA_ENV.items()]
    cmd = ['gz', 'sim', '-s', '-r', '-v', '2']
    if lc('headless').lower() == 'true':
        cmd.append('--headless-rendering')
    acts.append(ExecuteProcess(cmd=cmd + [world_path], name='gz_server', output='screen'))
    acts.append(Node(package='ros_gz_bridge', executable='parameter_bridge', name='ponte',
                     parameters=[{'config_file': bpath}], output='screen'))
    parms = [os.path.join(apgz, 'config', 'gazebo-iris-gimbal.parm')]
    if lc('streams').lower() == 'true':            # falha controlada do cap. 19: streams:=false
        parms.append(os.path.join(share, 'config', 'streams.parm'))
    params = ','.join(parms)
    sitl = ExecuteProcess(
        cmd=[sitl_bin, '-S', '--model', 'JSON', '--speedup', '1', '-I', '0',
             '--home', HOME, '--defaults', params, '-w'],
        cwd=run_dir, name='sitl', output='screen')
    acts.append(TimerAction(period=float(lc('sitl_delay')), actions=[sitl]))
    return acts


def generate_launch_description():
    home = os.path.expanduser('~')
    return LaunchDescription([
        DeclareLaunchArgument('sitl_bin', default_value=os.environ.get(
            'SITL_BIN', os.path.join(home, 'ardupilot_sitl', '4.4.4', 'arducopter'))),
        DeclareLaunchArgument('ardupilot_gazebo', default_value=os.environ.get(
            'ARDUPILOT_GAZEBO', os.path.join(home, 'ardupilot_gazebo'))),
        DeclareLaunchArgument('rig', default_value='light', choices=['light', 'full']),
        DeclareLaunchArgument('run_dir', default_value=os.path.join(home, '.ros', 'c18_sitl')),
        DeclareLaunchArgument('sitl_delay', default_value='6.0'),
        DeclareLaunchArgument('streams', default_value='true'),
        DeclareLaunchArgument('uav_model', default_value='iris_with_gimbal'),
        DeclareLaunchArgument('extra_resource', default_value=''),
        DeclareLaunchArgument('headless', default_value='true'),
        DeclareLaunchArgument('nvidia', default_value='true'),
        OpaqueFunction(function=setup),
    ])
