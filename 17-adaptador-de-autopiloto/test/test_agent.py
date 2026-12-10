"""Cap. 17: o agente de varredura testado sem SITL e sem simulador."""
import math
import subprocess
import threading
import time

import pytest
import rclpy
from rclpy.action import CancelResponse
from rclpy.executors import MultiThreadedExecutor
from rclpy.parameter import Parameter
from std_srvs.srv import Trigger
from uav_interfaces.action import ExecuteSectorScan

from c09_actions.scan_client import ABORTED, CANCELED, OK, REJECTED, run_scan
from c17_vehicle.kinematic import KinematicVehicle
from c17_vehicle.scan_agent import ScanAgent, plan_face
from c17_vehicle.vehicle import GotoStatus

NS = 'teste_c17'


def _goal(rows=2, cols=3, standoff=20.0, z_min=50.0, z_max=60.0):
    return ExecuteSectorScan.Goal(sector_id='F1', grid_rows=rows, grid_cols=cols,
                                  standoff_m=standoff, z_min=z_min, z_max=z_max)


def test_plan_face_for_uav1():
    wps = plan_face(2, 3, 20.0, 50.0, 60.0)          # face em x = -48, UAV do lado -x
    assert all(w[0] == -68.0 for w in wps)
    assert [w[1] for w in wps] == [-5.0, 0.0, 5.0, 5.0, 0.0, -5.0]
    assert [w[2] for w in wps] == [50.0] * 3 + [60.0] * 3


def test_kinematic_outcomes():
    v = KinematicVehicle(start=(0.0, 0.0, 10.0), speed=5.0)
    r = v.goto(10.0, 0.0, 10.0, timeout_s=10.0)
    assert r.status is GotoStatus.REACHED and v.position()[0] == pytest.approx(10.0, abs=0.2)
    assert v.goto(0.0, 0.0, 500.0, 10.0).status is GotoStatus.REJECTED
    assert v.goto(1000.0, 0.0, 10.0, timeout_s=1.0).status is GotoStatus.TIMEOUT
    assert v.goto(0.0, 0.0, 10.0, 10.0, should_stop=lambda: True).status is GotoStatus.ABORTED
    here = v.position()                                    # parada vence a chegada
    assert v.goto(*here, 10.0, should_stop=lambda: True).status is GotoStatus.ABORTED
    for bad in (math.nan, math.inf, 0.0, -1.0):
        r = v.goto(*here, bad)
        assert r.status is GotoStatus.REJECTED and r.detail.startswith('prazo inválido')
    landed = v.land(timeout_s=30.0)
    assert landed.ok and v.position()[2] == pytest.approx(0.0, abs=0.2)


def test_gz_backend_refuses_landing_and_has_no_pose_yet():
    from c17_vehicle.gz_velocity import GzVelocityVehicle
    rclpy.init()
    try:
        node = rclpy.create_node('gz_vehicle_test', namespace=NS)
        v = GzVelocityVehicle(node, 'uav9')
        assert v.ready() == 'sem odometria em /uav9/ground_truth/odom'
        assert all(math.isnan(c) for c in v.position())
        r = v.land(timeout_s=5.0)
        assert r.status is GotoStatus.REJECTED and 'pouso fora do escopo' in r.detail
        node.destroy_node()
    finally:
        rclpy.shutdown()


class FakeCamera:
    """Serviço /uav7/capture de mentira: responde `reply` depois de `delay_s`."""

    def __init__(self, reply=(True, 'ok'), delay_s=0.0):
        self.reply, self.delay_s, self.calls = reply, delay_s, 0
        self.node = rclpy.create_node('fake_camera')
        self.node.create_service(Trigger, '/uav7/capture', self._on_call)

    def _on_call(self, _req, resp):
        self.calls += 1
        time.sleep(self.delay_s)
        resp.success, resp.message = self.reply
        return resp


@pytest.fixture
def agent(request):
    rclpy.init()
    cfg = dict(getattr(request, 'param', {}))
    camera = cfg.pop('camera', None)
    params = [Parameter(k, value=v) for k, v in cfg.items()]
    node = ScanAgent(namespace=NS, parameter_overrides=params)
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(node)
    if camera is not None:
        node.fake = FakeCamera(**camera)
        ex.add_node(node.fake.node)
    spinner = threading.Thread(target=ex.spin, daemon=True)
    spinner.start()
    yield node
    ex.shutdown()
    spinner.join(timeout=5.0)
    assert not spinner.is_alive()
    node.action.destroy()
    node.destroy_node()
    if camera is not None:
        node.fake.node.destroy_node()
    rclpy.shutdown()


def test_scan_flies_every_point(agent):
    seen = []
    code, result = run_scan(rclpy.create_node('client', namespace=NS), _goal(),
                            on_feedback=seen.append)
    assert code == OK and result.success
    assert result.captures_ok == 0                      # câmera desligada: nada confirmado
    assert [f.current_waypoint for f in seen] == list(range(1, 7))
    assert agent.vehicle.position() == pytest.approx((-68.0, -5.0, 60.0), abs=0.2)


def test_waypoint_outside_fence_aborts(agent):
    code, result = run_scan(rclpy.create_node('client', namespace=NS), _goal(z_max=150.0))
    assert code == ABORTED and not result.success
    assert result.captures_ok == 0
    assert result.detail == 'ponto 4 recusado: (-68.0, 5.0, 150.0) fora da cerca'


@pytest.mark.parametrize('agent', [{'goto_timeout_s': 0.5}], indirect=True)
def test_slow_waypoint_times_out(agent):
    code, result = run_scan(rclpy.create_node('client', namespace=NS), _goal(cols=1))
    # do início (-68, 0, 60) ao ponto 1 (-68, 0, 50) são 10 m a 5 m/s: 2 s > 0,5 s
    assert code == ABORTED and result.captures_ok == 0
    assert result.detail == 'ponto 1 prazo vencido: 0.5 s sem chegar'


@pytest.mark.parametrize('agent', [{'time_scale': 1.0}], indirect=True)
def test_cancel_stops_the_vehicle_midway(agent):
    seen = []
    code, result = run_scan(rclpy.create_node('client', namespace=NS), _goal(rows=3),
                            cancel_after_s=3.5, on_feedback=seen.append)
    # ponto 1 em ~2,2 s, ponto 2 em ~3,2 s: o cancelamento pega o 3 no caminho
    assert code == CANCELED and 0 < len(seen) < 9
    assert result.detail == f'cancelada a caminho do ponto {len(seen) + 1}'


@pytest.mark.parametrize('agent', [{'capture': True}], indirect=True)
def test_capture_required_but_missing_aborts(agent):
    code, result = run_scan(rclpy.create_node('client', namespace=NS), _goal())
    assert code == ABORTED and result.captures_ok == 0
    assert result.detail == 'captura não confirmada no ponto 1: serviço /uav1/capture indisponível'


CAM = {'capture': True, 'uav': 'uav7'}


@pytest.mark.parametrize('agent', [dict(CAM, camera={})], indirect=True)
def test_counts_only_confirmed_captures(agent):
    code, result = run_scan(rclpy.create_node('client', namespace=NS), _goal())
    assert code == OK and result.captures_ok == 6 and agent.fake.calls == 6


@pytest.mark.parametrize('agent', [dict(CAM, camera={'reply': (False, '')})], indirect=True)
def test_capture_failure_without_message_aborts(agent):
    code, result = run_scan(rclpy.create_node('client', namespace=NS), _goal())
    assert code == ABORTED and result.captures_ok == 0
    assert result.detail == 'captura não confirmada no ponto 1: captura recusada sem motivo'


@pytest.mark.parametrize('agent', [dict(CAM, camera={'delay_s': 3.0})], indirect=True)
def test_cancel_during_capture_is_canceled_not_succeeded(agent):
    code, result = run_scan(rclpy.create_node('client', namespace=NS), _goal(rows=1, cols=1),
                            cancel_after_s=1.0)       # um ponto só; a captura leva 3 s
    assert code == CANCELED and result.captures_ok == 0
    assert result.detail == 'cancelada na captura do ponto 1'


class FakeHandle:
    """Meta de mentira para provar a decisão entre cancelar e encerrar."""

    def __init__(self, n, cancel_requested=False):
        self.goal_id = type('Id', (), {'uuid': bytes([n]) * 16})()
        self.is_cancel_requested, self.calls = cancel_requested, []

    def __getattr__(self, name):                  # succeed / abort / canceled / execute
        return lambda: self.calls.append(name)


def test_finish_and_cancel_are_decided_under_one_lock(agent):
    late = FakeHandle(1)
    assert agent._finish(late, 'succeed') == 'succeed' and late.calls == ['succeed']
    assert agent._on_cancel(late) == CancelResponse.REJECT     # já encerrando: recusa
    early = FakeHandle(2, cancel_requested=True)
    assert agent._on_cancel(early) == CancelResponse.ACCEPT
    assert agent._finish(early, 'succeed') == 'canceled' and early.calls == ['canceled']


def test_result_never_says_success_when_the_goal_was_not_succeeded(agent, monkeypatch):
    real = ScanAgent._finish
    monkeypatch.setattr(ScanAgent, '_finish',
                        lambda self, gh, kind: real(self, gh, kind) if kind != 'succeed'
                        else (gh.abort(), 'abort')[1])
    code, result = run_scan(rclpy.create_node('client', namespace=NS), _goal(rows=1, cols=1))
    assert code == ABORTED and not result.success
    assert result.detail == 'cancelamento sem transição; abortada depois do último ponto'


def test_accepted_goal_counts_as_busy_until_it_runs(agent):
    h = FakeHandle(3)
    agent._on_accepted(h)
    assert h.calls == ['execute'] and agent.busy()             # o encerramento espera
    agent._pending.discard(bytes(h.goal_id.uuid))
    assert not agent.busy()


def test_execute_transition_failure_still_runs_the_goal(agent):
    ran = []
    agent.action.notify_execute = lambda handle, callback: ran.append(callback)
    h = FakeHandle(5)

    def boom():
        raise RuntimeError('transição inválida')
    h.execute = boom                                # cancelado entre a checagem e o EXECUTING
    agent._on_accepted(h)
    assert ran == [agent._execute] and agent.busy()  # o execute roda e fecha a meta
    agent._pending.discard(bytes(h.goal_id.uuid))


def test_bad_goto_timeout_is_fatal():
    p = subprocess.run(['ros2', 'run', 'c17_vehicle', 'scan_agent', '--ros-args',
                        '-r', '__ns:=/teste_c17c', '-p', 'goto_timeout_s:=.nan'],
                       capture_output=True, text=True, timeout=30)
    assert p.returncode == 1
    assert 'goto_timeout_s: prazo inválido: nan' in p.stderr


def test_unknown_backend_is_fatal():
    p = subprocess.run(['ros2', 'run', 'c17_vehicle', 'scan_agent', '--ros-args',
                        '-r', '__ns:=/teste_c17b', '-p', 'backend:=px4'],
                       capture_output=True, text=True, timeout=30)
    assert p.returncode == 1
    assert "backend desconhecido: 'px4' (kinematic | gz)" in p.stderr


def test_rejects_goal_when_bad(agent):
    assert run_scan(rclpy.create_node('client', namespace=NS), _goal(rows=0))[0] == REJECTED
