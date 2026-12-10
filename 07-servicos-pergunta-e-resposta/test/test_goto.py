"""Cap. 7: os quatro desfechos de uma chamada de serviço, executados."""
import threading

import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter

from c07_services.goto_client import OK, REFUSED, TIMEOUT, UNAVAILABLE, call_goto
from c07_services.goto_server import GotoServer, reachable

NS = 'teste_c07'   # namespace próprio: colcon test pode rodar pacotes em paralelo


def test_reachable_band():
    assert reachable(10.0) and not reachable(0.0) and not reachable(80.0)


@pytest.fixture
def ros():
    rclpy.init()
    yield
    rclpy.shutdown()


def _serve(server):
    """Servidor girando no seu próprio executor, numa thread à parte."""
    ex = SingleThreadedExecutor()
    ex.add_node(server)
    t = threading.Thread(target=ex.spin, daemon=True)
    t.start()
    return ex


def test_reached_and_refused(ros):
    ex = _serve(GotoServer(namespace=NS))
    client = rclpy.create_node('client', namespace=NS)
    assert call_goto(client, 1.0, 2.0, 10.0)[0] == OK
    assert call_goto(client, 1.0, 2.0, 80.0)[0] == REFUSED
    ex.shutdown()


def test_no_server_is_unavailable(ros):
    client = rclpy.create_node('client', namespace=NS)
    assert call_goto(client, 0.0, 0.0, 10.0, wait_s=0.5)[0] == UNAVAILABLE


def test_slow_server_times_out(ros):
    server = GotoServer(namespace=NS, parameter_overrides=[Parameter('delay_s', value=3.0)])
    ex = _serve(server)
    client = rclpy.create_node('client', namespace=NS)
    code, resp = call_goto(client, 0.0, 0.0, 10.0, timeout_s=1.0)
    assert code == TIMEOUT and resp is None
    ex.shutdown()
