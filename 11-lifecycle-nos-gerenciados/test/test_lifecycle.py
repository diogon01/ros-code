"""Cap. 11: transições do nó gerenciado, de dentro e de fora."""
import subprocess
import sys
import threading
import time

import pytest
import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.lifecycle import TransitionCallbackReturn
from rclpy.parameter import Parameter
from sensor_msgs.msg import BatteryState

from c11_lifecycle.bring_up import OK, REFUSED, TIMEOUT, UNAVAILABLE, bring_up
from c11_lifecycle.managed_state import ManagedUavState, check_params

NS = 'teste_c11'


@pytest.fixture
def system():
    rclpy.init()
    node = ManagedUavState(namespace=NS, parameter_overrides=[Parameter('period_s', value=0.1)])
    listener = rclpy.create_node('listener', namespace=NS)
    got = []
    listener.create_subscription(BatteryState, 'battery', lambda m: got.append(m.percentage), 10)
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(node)
    ex.add_node(listener)
    spinner = threading.Thread(target=ex.spin, daemon=True)
    spinner.start()
    yield node, got
    ex.shutdown()
    spinner.join(timeout=5.0)
    node.destroy_node()
    listener.destroy_node()
    rclpy.shutdown()


def _state(node):
    return node._state_machine.current_state[1]


def test_check_params():
    assert check_params(0.5, 0.003) == ''
    assert check_params(0.0, 0.003) == 'period_s precisa ser positivo'
    assert check_params(0.5, 2.0) == 'drain_per_tick precisa estar entre 0 e 1'


def test_publishes_only_when_active(system):
    node, got = system
    time.sleep(0.5)
    assert got == []                                       # unconfigured: nem publicador há
    assert node.trigger_configure() == TransitionCallbackReturn.SUCCESS
    time.sleep(0.5)
    assert got == [] and _state(node) == 'inactive'
    assert node.trigger_activate() == TransitionCallbackReturn.SUCCESS
    time.sleep(1.0)
    assert len(got) >= 5 and _state(node) == 'active'
    assert node.trigger_deactivate() == TransitionCallbackReturn.SUCCESS
    time.sleep(0.3)
    n, level = len(got), node._level
    time.sleep(1.0)
    assert len(got) == n and node._level == level          # inativo: nada anda
    assert node.trigger_activate() == TransitionCallbackReturn.SUCCESS
    time.sleep(0.5)
    assert len(got) > n and got[n] == pytest.approx(level - 0.003)   # continua de onde parou


def test_bad_param_refuses_configure(system):
    node, _ = system
    node.set_parameters([Parameter('period_s', value=0.0)])
    assert node.trigger_configure() == TransitionCallbackReturn.FAILURE
    assert _state(node) == 'unconfigured'
    node.set_parameters([Parameter('period_s', value=0.1)])
    assert node.trigger_configure() == TransitionCallbackReturn.SUCCESS


def test_cleanup_and_reconfigure(system):
    node, got = system
    node.trigger_configure()
    node.trigger_activate()
    node.trigger_deactivate()
    assert node.trigger_cleanup() == TransitionCallbackReturn.SUCCESS
    assert _state(node) == 'unconfigured' and node._battery_pub is None
    assert len(node._managed_entities) == 0          # nada destruído ficou na lista
    node.trigger_configure()
    node.trigger_activate()
    time.sleep(0.5)
    assert len(got) >= 2 and _state(node) == 'active'


def test_shutdown_from_active(system):
    node, _ = system
    node.trigger_configure()
    node.trigger_activate()
    assert node.trigger_shutdown() == TransitionCallbackReturn.SUCCESS
    assert _state(node) == 'finalized'
    assert node._timer is None and len(node._managed_entities) == 0


def test_bring_up_from_outside(system):
    node, got = system
    client = rclpy.create_node('bring_up', namespace=NS)
    try:
        assert bring_up(client) == (OK, 'active')
        time.sleep(0.5)
        assert len(got) >= 2
        assert bring_up(client)[0] == REFUSED    # já ativo: configure não é transição válida
    finally:
        client.destroy_node()


def test_main_process_exits_clean_on_sigint():
    import signal
    p = subprocess.Popen([sys.executable, '-m', 'c11_lifecycle.managed_state', '--ros-args',
                          '-r', '__ns:=/teste_c11_proc'],
                         stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    time.sleep(2.0)
    p.send_signal(signal.SIGINT)
    out, _ = p.communicate(timeout=10)
    assert p.returncode == 0, out
    assert 'Traceback' not in out, out


def test_bring_up_unavailable():
    rclpy.init()
    try:
        client = rclpy.create_node('bring_up', namespace='teste_c11_vazio')
        assert bring_up(client, wait_s=1.0) == (UNAVAILABLE, '?')
    finally:
        rclpy.shutdown()
