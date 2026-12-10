"""Cap. 14: o YAML da ponte, o relógio e o sistema inteiro."""
import os
import shutil
import signal
import subprocess
import time

import pytest

from c14_bridge.bridge_config import bridge_yaml


def test_bridge_yaml_entries():
    ents = bridge_yaml(['uav1', 'uav2'])
    assert ents[0]['ros_topic_name'] == '/clock' and ents[0]['direction'] == 'GZ_TO_ROS'
    assert 'lazy' not in ents[0]                          # o relógio nunca é preguiçoso
    cams = [e for e in ents if 'camera' in e['ros_topic_name']]
    assert len(cams) == 4 and all(e['lazy'] for e in cams)
    assert {e['ros_topic_name'] for e in cams} == {
        '/uav1/camera/image_raw', '/uav1/camera/camera_info',
        '/uav2/camera/image_raw', '/uav2/camera/camera_info'}
    assert all('lazy' not in e for e in bridge_yaml(['uav1'], lazy_cameras=False))


def test_probe_without_clock_gives_up():
    p = subprocess.run(['ros2', 'run', 'c14_bridge', 'sim_probe', '--ros-args',
                        '-r', '__ns:=/teste_c14_sem', '-p', 'use_sim_time:=true'],
                       capture_output=True, text=True, timeout=40)
    out = p.stdout + p.stderr
    assert p.returncode == 1, out
    assert 'nenhum /clock em 10 s' in out, out


@pytest.mark.skipif(shutil.which('nvidia-smi') is None, reason='sem GPU NVIDIA para renderizar')
def test_clock_and_camera_cross_the_bridge():
    # Partição própria do Gazebo e domínio próprio do ROS: outro teste pode ter
    # um mundo com o mesmo /uav1 no ar ao mesmo tempo.
    env = dict(os.environ, GZ_PARTITION='teste_c14', ROS_DOMAIN_ID='42')
    launch = subprocess.Popen(['ros2', 'launch', 'c14_bridge', 'ponte.launch.py'],
                              stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
                              start_new_session=True, env=env)
    try:
        topics = ''
        deadline = time.monotonic() + 60
        while time.monotonic() < deadline and '/uav1/camera/image_raw' not in topics:
            topics = subprocess.run(['ros2', 'topic', 'list', '--no-daemon'],
                                    capture_output=True, text=True, timeout=20, env=env).stdout
            time.sleep(1.0)
        assert '/clock' in topics and '/uav1/camera/image_raw' in topics, topics
        # Anunciado não é entregue: um quadro precisa atravessar a ponte (lazy).
        frame = subprocess.run(['ros2', 'topic', 'echo', '--once', '--no-daemon',
                                '/uav1/camera/image_raw', '--field', 'encoding'],
                               capture_output=True, text=True, timeout=30, env=env)
        assert frame.stdout.strip().startswith('rgb8'), frame.stdout + frame.stderr
        p = subprocess.run(['ros2', 'run', 'c14_bridge', 'sim_probe', '--ros-args',
                            '-p', 'use_sim_time:=true'],
                           capture_output=True, text=True, timeout=60, env=env)
        assert p.returncode == 0, p.stdout + p.stderr
        assert '5 ticks de 1 s' in p.stdout + p.stderr
    finally:
        os.killpg(launch.pid, signal.SIGINT)
        out, _ = launch.communicate(timeout=40)
    assert 'Entity creation successful' in out, out
