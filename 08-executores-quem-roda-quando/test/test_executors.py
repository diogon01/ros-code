"""Cap. 8: o mesmo nó, quatro executores, e quem fica bloqueado."""
import threading
import time

import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter

from c07_services.goto_server import GotoServer
from c08_executors.mission import WAYPOINTS, Mission, make_executor

NS = 'teste_c08'   # namespace próprio: colcon test pode rodar pacotes em paralelo


@pytest.fixture
def server():
    """Servidor do cap. 7, com 1 s de atraso, girando na sua própria thread."""
    rclpy.init()
    srv = GotoServer(namespace=NS, parameter_overrides=[Parameter('delay_s', value=1.0)])
    ex = SingleThreadedExecutor()
    ex.add_node(srv)
    threading.Thread(target=ex.spin, daemon=True).start()
    yield
    ex.shutdown()
    rclpy.shutdown()


def _run(mode: str, budget_s: float):
    node = Mission(namespace=NS, parameter_overrides=[Parameter('mode', value=mode)])
    assert node._cli.wait_for_service(timeout_sec=5.0)
    executor = make_executor(mode)
    executor.add_node(node)
    if mode == 'thread':
        threading.Thread(target=executor.spin, daemon=True).start()
        node.run_blocking()
    else:
        deadline = time.monotonic() + budget_s
        while not node.done.is_set() and time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.1)
    executor.shutdown()
    return node.results


def test_naive_blocks_the_node(server):
    results = _run('naive', budget_s=8.0)
    assert results, 'deveria ter tentado ao menos um ponto'
    wp, outcome, beats = results[0]
    assert outcome == 'travado'      # a resposta nunca foi processada
    assert beats == 0                # e o pulso parou durante a espera


@pytest.mark.parametrize('mode', ['mt', 'async', 'thread'])
def test_other_modes_reach_all_points(server, mode):
    results = _run(mode, budget_s=10.0)
    assert [r[1] for r in results] == ['chegou'] * len(WAYPOINTS)
    assert all(beats > 0 for _, _, beats in results)   # o pulso seguiu vivo
