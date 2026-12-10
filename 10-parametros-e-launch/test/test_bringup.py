"""Cap. 10: parâmetros em YAML, prontidão e o launch inteiro."""
import os
import subprocess
import sys

import rclpy
import yaml

from c10_bringup.wait_ready import wait_ready

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def test_yaml_matches_any_namespace():
    with open(os.path.join(HERE, 'config', 'uav.yaml')) as f:
        cfg = yaml.safe_load(f)
    assert cfg['/**/scan_server']['ros__parameters'] == {'step_s': 0.2, 'battery_per_wp': 0.01}
    assert cfg['/**/goto_server']['ros__parameters'] == {'delay_s': 0.0}


def test_nothing_ready_without_servers():
    rclpy.init()
    try:
        node = rclpy.create_node('wr', namespace='teste_c10_vazio')
        assert wait_ready(node, 1.0) == ['serviço goto', 'action execute_sector_scan']
    finally:
        rclpy.shutdown()


def _launch(*args, timeout=60):
    cmd = ['ros2', 'launch', 'c10_bringup', 'uav.launch.py', *args]
    p = subprocess.run(cmd, capture_output=True, text=True, timeout=timeout)
    return p.returncode, p.stdout + p.stderr


def test_ready_gate_waits_for_slow_server():
    rc, out = _launch('ns:=teste_c10a', 'gate:=pronto', 'server_delay:=3.0')
    assert rc == 0, out
    assert 'UAV pronto em' in out, out
    assert 'concluída: fotos=12' in out, out


def test_ready_gate_cancels_mission_when_not_ready():
    rc, out = _launch('ns:=teste_c10b', 'gate:=pronto', 'server_delay:=10.0', 'ready_timeout:=3.0')
    assert rc == 0, out          # contrato do launch: Shutdown não propaga a falha do filho
    assert 'não ficou pronto em 3 s: action execute_sector_scan' in out, out
    assert 'missão cancelada' in out, out
    assert 'scan_client' not in out, out


def test_ready_timeout_must_be_finite():
    p = subprocess.run(['ros2', 'run', 'c10_bringup', 'wait_ready', '--ros-args',
                        '-r', '__ns:=/teste_c10_inf', '-p', 'timeout_s:=.inf'],
                       capture_output=True, text=True, timeout=30)
    assert p.returncode == 1
    assert 'timeout_s precisa ser finito e positivo' in p.stdout + p.stderr
