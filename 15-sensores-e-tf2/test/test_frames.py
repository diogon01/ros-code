"""Cap. 15: a árvore de frames, com e sem simulador."""
import math
import os
import shutil
import signal
import subprocess
import time

import pytest
from rclpy.duration import Duration
from rclpy.time import Time
from tf2_ros import Buffer, ExtrapolationException

from c15_frames.frames import GIMBAL, OPTICAL, tf, tilt_quat


def _tree(stamp_s: float, tilt: float) -> Buffer:
    """A árvore do capítulo, montada à mão: uav2 em (68, 0, 60) virado para -x."""
    buf = Buffer(cache_time=Duration(seconds=10))
    stamp = Time(seconds=stamp_s).to_msg()
    yaw = (0.0, 0.0, math.sin(math.pi / 2), math.cos(math.pi / 2))
    links = [(tf('map', 'world', (0.0, 0.0, 0.0)), True),
             (tf('uav2/gimbal_link', 'uav2/camera_link', (0.0, 0.0, 0.0)), True),
             (tf('world', 'uav2/base_link', (68.0, 0.0, 60.0), yaw), False),
             (tf('uav2/base_link', 'uav2/gimbal_link', GIMBAL, tilt_quat(tilt)), False)]
    for t, static in links:
        t.header.stamp = stamp
        (buf.set_transform_static if static else buf.set_transform)(t, 'teste')
    return buf


def test_camera_pose_in_map():
    t = _tree(10.0, 0.0).lookup_transform('map', 'uav2/camera_link', Time(seconds=10.0))
    p = t.transform.translation
    # 0,3 m à frente do corpo, que olha para -x: x = 68 - 0,3; 0,1 m abaixo.
    assert (round(p.x, 3), round(p.y, 3), round(p.z, 3)) == (67.7, 0.0, 59.9)


def test_tilt_rotates_camera_down():
    t = _tree(10.0, 1.0).lookup_transform('uav2/base_link', 'uav2/camera_link',
                                          Time(seconds=10.0))
    q = t.transform.rotation
    pitch = math.asin(max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x))))
    assert pitch == pytest.approx(1.0, abs=1e-6)


def test_lookup_at_wrong_clock_fails():
    """Carimbo de parede (~1,8e9 s) e pergunta em tempo simulado (10 s)."""
    buf = _tree(1.8e9, 0.0)
    with pytest.raises(ExtrapolationException, match='extrapolation'):
        buf.lookup_transform('map', 'uav2/camera_link', Time(seconds=10.0))


def _rotate(q, v):
    """Gira o vetor v pelo quatérnion q = (x, y, z, w)."""
    x, y, z, w = q
    ux, uy, uz = v
    # v' = v + 2w(u x v) + 2 u x (u x v), com u = (x, y, z)
    cx, cy, cz = y * uz - z * uy, z * ux - x * uz, x * uy - y * ux
    ccx, ccy, ccz = y * cz - z * cy, z * cx - x * cz, x * cy - y * cx
    return (ux + 2 * (w * cx + ccx), uy + 2 * (w * cy + ccy), uz + 2 * (w * cz + ccz))


def test_optical_axes_follow_rep_103():
    """No óptico, z olha para a frente (x de camera_link), x para a direita, y para baixo."""
    assert _rotate(OPTICAL, (0, 0, 1)) == pytest.approx((1, 0, 0))
    assert _rotate(OPTICAL, (1, 0, 0)) == pytest.approx((0, -1, 0))
    assert _rotate(OPTICAL, (0, 1, 0)) == pytest.approx((0, 0, -1))


def test_probe_without_camera_gives_up():
    p = subprocess.run(['ros2', 'run', 'c15_frames', 'frame_probe', '--ros-args',
                        '-r', '__ns:=/teste_c15p', '-p', 'uav:=uav9', '-p', 'n:=2',
                        '-p', 'total_s:=2.0'], capture_output=True, text=True, timeout=30)
    out = p.stdout + p.stderr
    assert p.returncode == 1, out
    assert 'prazo total vencido: 0 de 2 imagens' in out and '0/2 poses resolvidas' in out
    bad = subprocess.run(['ros2', 'run', 'c15_frames', 'frame_probe', '--ros-args',
                          '-r', '__ns:=/teste_c15p', '-p', 'n:=0'],
                         capture_output=True, text=True, timeout=30)
    assert bad.returncode == 1 and 'n precisa ser positivo' in bad.stderr
    inf = subprocess.run(['ros2', 'run', 'c15_frames', 'frame_probe', '--ros-args',
                          '-r', '__ns:=/teste_c15p', '-p', 'total_s:=.inf'],
                         capture_output=True, text=True, timeout=30)
    assert inf.returncode == 1 and 'total_s precisa ser finito e positivo' in inf.stderr


def test_bad_stamp_mode_is_fatal():
    p = subprocess.run(['ros2', 'run', 'c15_frames', 'frames', '--ros-args',
                        '-r', '__ns:=/teste_c15', '-p', 'stamp:=agora'],
                       capture_output=True, text=True, timeout=30)
    assert p.returncode == 1
    assert "stamp precisa ser 'odom' ou 'wall'" in p.stderr


@pytest.mark.skipif(shutil.which('nvidia-smi') is None, reason='sem GPU NVIDIA para renderizar')
def test_probe_resolves_camera_pose():
    env = dict(os.environ, GZ_PARTITION='teste_c15', ROS_DOMAIN_ID='43')
    launch = subprocess.Popen(['ros2', 'launch', 'c15_frames', 'frames.launch.py', 'uavs:=1'],
                              stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
                              start_new_session=True, env=env)
    try:
        time.sleep(12)
        p = subprocess.run(['ros2', 'run', 'c15_frames', 'frame_probe', '--ros-args',
                            '-p', 'use_sim_time:=true', '-p', 'n:=3'],
                           capture_output=True, text=True, timeout=60, env=env)
        out = p.stdout + p.stderr
        assert p.returncode == 0, out
        assert '3/3 poses resolvidas' in out
        assert '(-67.70, 0.00, 59.90)' in out, out     # uav1: x = -68 + 0,3
    finally:
        os.killpg(launch.pid, signal.SIGINT)
        launch.communicate(timeout=40)
