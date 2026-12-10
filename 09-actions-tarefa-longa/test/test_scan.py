"""Cap. 9: os desfechos de uma action, executados contra o servidor real."""
import threading

import pytest
import rclpy
from rclpy.executors import MultiThreadedExecutor, SingleThreadedExecutor
from rclpy.parameter import Parameter
from uav_interfaces.action import ExecuteSectorScan

from c09_actions.scan_client import ABORTED, CANCELED, NO_RESULT, OK, REJECTED, run_scan
from c09_actions.scan_server import ScanServer, check_goal, check_params, plan_waypoints

NS = 'teste_c09'   # namespace próprio: colcon test pode rodar pacotes em paralelo


def _goal(rows=3, cols=4, standoff=6.0, z_min=5.0, z_max=25.0):
    return ExecuteSectorScan.Goal(sector_id='S1', grid_rows=rows, grid_cols=cols,
                                  standoff_m=standoff, z_min=z_min, z_max=z_max)


def test_plan_is_a_bottom_up_serpentine():
    wps = plan_waypoints(2, 3, 6.0, 5.0, 25.0)
    assert len(wps) == 6
    assert [w[0] for w in wps] == [0.0, 1.0, 2.0, 2.0, 1.0, 0.0]
    assert wps[0][2] == 5.0 and wps[-1][2] == 25.0
    assert all(w[1] == -6.0 for w in wps)


def test_check_goal():
    assert check_goal(_goal()) == ''
    assert check_goal(_goal(rows=0)) == 'grade vazia'
    assert check_goal(_goal(z_min=30.0)) == 'z_min precisa ser menor que z_max'
    assert check_goal(_goal(z_min=25.0)) == 'z_min precisa ser menor que z_max'
    assert check_goal(_goal(z_max=float('nan'))) == 'distância ou altitude não é um número finito'
    assert check_goal(_goal(rows=100, cols=100)) == 'grade com mais de 400 pontos'


@pytest.fixture
def server(request):
    rclpy.init()
    params = [Parameter('step_s', value=0.05)]
    params += [Parameter(k, value=v) for k, v in getattr(request, 'param', {}).items()]
    node = ScanServer(namespace=NS, parameter_overrides=params)
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(node)
    spinner = threading.Thread(target=ex.spin, daemon=True)
    spinner.start()
    yield node
    ex.shutdown()
    spinner.join(timeout=5.0)
    assert not spinner.is_alive()
    node.action.destroy()
    node.destroy_node()
    rclpy.shutdown()


def test_succeeds_with_feedback(server):
    seen = []
    code, result = run_scan(rclpy.create_node('client', namespace=NS), _goal(), on_feedback=seen.append)
    assert code == OK and result.success and result.captures_ok == 12
    assert [f.current_waypoint for f in seen] == list(range(1, 13))
    assert seen[-1].percent == 100.0


def test_rejects_bad_goal(server):
    assert run_scan(rclpy.create_node('client', namespace=NS), _goal(rows=0))[0] == REJECTED


def test_cancel_midway(server):
    code, result = run_scan(rclpy.create_node('client', namespace=NS), _goal(rows=6, cols=5),
                            cancel_after_s=0.4)
    assert code == CANCELED and not result.success
    assert 0 < result.captures_ok < 30


@pytest.mark.parametrize('server', [{'battery_per_wp': 0.05}], indirect=True)
def test_aborts_on_low_battery(server):
    code, result = run_scan(rclpy.create_node('client', namespace=NS), _goal(rows=6, cols=5))
    assert code == ABORTED and not result.success
    assert result.captures_ok == 17          # 1,00 - 17 x 0,05 = 0,15 < 0,20
    assert 'abortada' in result.detail


def test_no_result_in_time(server):
    code, result = run_scan(rclpy.create_node('client', namespace=NS), _goal(rows=6, cols=5),
                            result_s=0.5)
    assert code == NO_RESULT and result is None


def test_only_one_scan_at_a_time(server):
    """Duas metas ao mesmo tempo: uma é aceita, a outra recusada."""
    a, b = rclpy.create_node('ca', namespace=NS), rclpy.create_node('cb', namespace=NS)
    results = {}

    def go(name, node):
        ex = SingleThreadedExecutor()      # um executor por thread
        results[name] = run_scan(node, _goal(rows=2, cols=3), executor=ex)[0]

    ts = [threading.Thread(target=go, args=(n, x)) for n, x in (('a', a), ('b', b))]
    for th in ts:
        th.start()
    for th in ts:
        th.join(timeout=20)
    assert sorted(results.values()) == [OK, REJECTED]


def test_check_params():
    assert check_params(0.2, 0.01) == ''
    assert check_params(0.0, 0.01) == 'step_s precisa ser positivo'
    assert check_params(0.2, 1.5) == 'battery_per_wp precisa estar entre 0 e 1'


def test_yaml_wildcard_reaches_node(tmp_path):
    """O YAML passa pelo rcl de verdade: com /** casa em qualquer namespace; sem, não."""
    for key, expected in (('/**/scan_server', 0.5), ('scan_server', 0.2)):
        f = tmp_path / 'p.yaml'
        f.write_text(f'{key}:\n  ros__parameters:\n    step_s: 0.5\n')
        rclpy.init(args=['--ros-args', '--params-file', str(f)])
        try:
            node = ScanServer(namespace='teste_c09_yaml')
            assert node.get_parameter('step_s').value == expected
            assert node._pair[0] == expected
            node.action.destroy()
            node.destroy_node()
        finally:
            rclpy.shutdown()


def test_set_parameters_validates_then_applies(server):
    """Pelo caminho do ROS (set_parameters): recusa sem mudar; aceita e aplica."""
    from rclpy.parameter import Parameter
    res = server.set_parameters([Parameter('step_s', value=-1.0)])[0]
    assert not res.successful and res.reason == 'step_s precisa ser positivo'
    assert server._pair[0] == 0.05 and server.get_parameter('step_s').value == 0.05
    res = server.set_parameters([Parameter('step_s', value=0.1)])[0]
    assert res.successful and server._pair == (0.1, 0.01)
    server.set_parameters([Parameter('step_s', value=0.05)])
