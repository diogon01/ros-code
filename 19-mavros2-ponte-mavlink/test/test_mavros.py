"""Cap. 19: o adaptador MAVROS contra um MAVROS de mentira e, se houver, contra o SITL."""
import math
import os
import shutil
import subprocess
import threading
import time

import pytest
import rclpy
from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import State, StatusText
from mavros_msgs.srv import CommandBool, CommandTOL, SetMode
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import qos_profile_sensor_data

from c17_vehicle.vehicle import GotoStatus
from c18_sitl.procs import check_stopped, port_busy
from c19_mavros.mavros_vehicle import MavrosVehicle

NS = '/uav8/mavros'


class FakeMavros:
    """Imita o MAVROS + ArduCopter no essencial: modo, arm com PreArm, decolagem, setpoint, pouso."""

    def __init__(self, refuse_arm=0, honour_mode=True, publish_pose=True, speed=20.0,
                 refuse_text='PreArm: Need Position Estimate', arm_delay=0.0, start=(0.0, 0.0, 0.0)):
        self.n = rclpy.create_node('fake_mavros')
        self.refuse_arm, self.honour_mode, self.publish_pose = refuse_arm, honour_mode, publish_pose
        self.speed, self.refuse_text, self.arm_delay = speed, refuse_text, arm_delay
        self.mode_calls = 0
        self.mode, self.armed, self.pos, self.target = 'STABILIZE', False, list(start), None
        self.arm_calls, self.lock = 0, threading.Lock()
        self.p_state = self.n.create_publisher(State, f'{NS}/state', 10)
        self.p_pose = self.n.create_publisher(PoseStamped, f'{NS}/local_position/pose',
                                              qos_profile_sensor_data)
        self.p_text = self.n.create_publisher(StatusText, f'{NS}/statustext/recv',
                                              qos_profile_sensor_data)
        self.n.create_service(SetMode, f'{NS}/set_mode', self._set_mode)
        self.n.create_service(CommandBool, f'{NS}/cmd/arming', self._arm)
        self.n.create_service(CommandTOL, f'{NS}/cmd/takeoff', self._takeoff)
        self.n.create_subscription(PoseStamped, f'{NS}/setpoint_position/local', self._sp, 10)
        self.n.create_timer(0.05, self._tick)

    def _set_mode(self, req, resp):
        self.mode_calls += 1
        if self.honour_mode:
            self.mode = req.custom_mode
        resp.mode_sent = True
        return resp

    def _arm(self, req, resp):
        self.arm_calls += 1
        time.sleep(self.arm_delay)
        if self.arm_calls <= self.refuse_arm:
            if self.refuse_text:                  # '' = recusa sem PreArm nenhum
                self.p_text.publish(StatusText(severity=2, text=self.refuse_text))
            resp.success, resp.result = False, 4
        else:
            self.armed, resp.success, resp.result = True, True, 0
        return resp

    def _takeoff(self, req, resp):
        ok = self.armed and self.mode == 'GUIDED'
        if ok:
            self.target = [self.pos[0], self.pos[1], req.altitude]
        resp.success, resp.result = ok, 0 if ok else 4
        return resp

    def _sp(self, msg):
        p = msg.pose.position
        self.target = [p.x, p.y, p.z]

    def _tick(self):
        with self.lock:
            if self.mode == 'LAND' and self.armed:
                self.target = [self.pos[0], self.pos[1], 0.0]
                if self.pos[2] < 0.05:
                    self.armed = False
            if self.target and self.armed:
                d = [t - c for t, c in zip(self.target, self.pos)]
                n = math.sqrt(sum(x * x for x in d))
                step = min(n, self.speed * 0.05)
                if n > 0:
                    self.pos = [c + x / n * step for c, x in zip(self.pos, d)]
        self.p_state.publish(State(connected=True, armed=self.armed, guided=True, mode=self.mode))
        if self.publish_pose:
            m = PoseStamped()
            m.header.frame_id = 'map'
            m.pose.position.x, m.pose.position.y, m.pose.position.z = self.pos
            m.pose.orientation.w = 1.0
            self.p_pose.publish(m)


@pytest.fixture
def rig():
    rclpy.init()
    made = []

    def make(**kw):
        fake = FakeMavros(**kw)
        node = rclpy.create_node('c19_test')
        v = MavrosVehicle(node, 'uav8', origin=(-68.0, 0.0, 0.0))
        ex = MultiThreadedExecutor(num_threads=4)
        ex.add_node(fake.n)
        ex.add_node(node)
        th = threading.Thread(target=ex.spin, daemon=True)
        th.start()
        made.append((ex, th, fake.n, node))
        return fake, v

    yield make
    for ex, th, a, b in made:
        ex.shutdown()
        th.join(timeout=5.0)
        a.destroy_node()
        b.destroy_node()
    rclpy.shutdown()


def _until_ready(v, s=5.0):
    t = time.monotonic() + s
    while v.ready() and time.monotonic() < t:
        time.sleep(0.05)
    return v.ready()


def test_full_flight_insists_through_prearm(rig):
    fake, v = rig(refuse_arm=2)
    assert _until_ready(v) == ''
    r = v.takeoff(10.0, 20.0)
    assert r.status is GotoStatus.REACHED, r
    assert 'armou na tentativa 3' in r.detail and 'PreArm: Need Position Estimate' in r.detail
    r = v.goto(-68.0, 5.0, 15.0, 10.0)
    assert r.status is GotoStatus.REACHED and fake.target[:2] == pytest.approx([0.0, 5.0])
    r = v.land(20.0)
    assert r.status is GotoStatus.REACHED and r.detail == 'no chão e desarmado'


def test_mode_not_confirmed_times_out(rig):
    fake, v = rig(honour_mode=False)              # o pedido sai, mas o modo não muda
    assert _until_ready(v) == ''
    r = v.takeoff(10.0, 3.0)
    assert r.status is GotoStatus.TIMEOUT and 'GUIDED não confirmado (timeout)' in r.detail
    assert fake.arm_calls == 0                    # não arma sem o modo confirmado


def test_non_transient_prearm_is_a_real_refusal(rig):
    fake, v = rig(refuse_arm=100, refuse_text='PreArm: Throttle below failsafe')
    assert _until_ready(v) == ''
    r = v.takeoff(10.0, 20.0)
    assert r.status is GotoStatus.REJECTED and 'Throttle below failsafe' in r.detail
    assert fake.arm_calls == 1                    # não insiste numa recusa de verdade


def test_transient_only_by_the_reason_start():
    from c19_mavros.mavros_vehicle import transient
    assert transient('PreArm: Need Position Estimate')
    assert not transient('PreArm: Compass not healthy, gps ok')    # "gps" no meio não conta
    assert not transient('EKF3 IMU0 is using GPS')                  # não é PreArm


def test_silent_refusals_give_up(rig):
    fake, v = rig(refuse_arm=100, refuse_text='')
    assert _until_ready(v) == ''
    r = v.takeoff(10.0, 30.0)
    assert r.status is GotoStatus.REJECTED and 'sem PreArm' in r.detail
    assert fake.arm_calls == 3                    # insiste pouco quando o autopiloto não explica


def test_takeoff_only_near_origin(rig):
    fake, v = rig(start=(3.0, 0.0, 0.0))          # no chão, mas a 3 m da origem
    assert _until_ready(v) == ''
    r = v.takeoff(10.0, 5.0)
    assert r.status is GotoStatus.REJECTED and 'origem' in r.detail and fake.mode_calls == 0


def test_hover_checks_link_before_time(rig):
    fake, v = rig()
    assert _until_ready(v) == ''
    assert v.takeoff(10.0, 20.0).ok
    fake.publish_pose = False
    time.sleep(1.5)                               # pose já velha quando o tempo acaba
    r = v.hover(0.01)
    assert r.status is GotoStatus.ABORTED and 'pose local parada' in r.detail
    fake.publish_pose = True
    assert _until_ready(v) == ''
    assert v.land(20.0).status is GotoStatus.REACHED


def test_nothing_is_sent_after_stop(rig):
    fake, v = rig()
    assert _until_ready(v) == ''
    r = v.takeoff(10.0, 5.0, should_stop=lambda: True)
    assert r.status is GotoStatus.ABORTED and fake.mode_calls == 0 and fake.arm_calls == 0


def test_stop_while_arm_service_is_pending(rig):
    fake, v = rig(arm_delay=5.0)                  # o serviço demora: a parada não espera
    assert _until_ready(v) == ''
    t0 = time.monotonic()
    r = v.takeoff(10.0, 30.0, should_stop=lambda: time.monotonic() - t0 > 1.5)
    assert r.status is GotoStatus.ABORTED and time.monotonic() - t0 < 3.0
    assert fake.arm_calls == 1


def test_takeoff_target_is_checked_before_arming(rig):
    fake, v = rig()
    assert _until_ready(v) == ''
    for z in (math.nan, 0.5, 500.0):
        assert v.takeoff(z, 5.0).status is GotoStatus.REJECTED
    assert fake.mode_calls == 0 and fake.arm_calls == 0


def test_precedence_and_link_loss_in_flight(rig):
    fake, v = rig()
    assert _until_ready(v) == ''
    assert v.takeoff(10.0, 20.0).ok
    here = v.position()
    assert v.goto(*here, 5.0, should_stop=lambda: True).status is GotoStatus.ABORTED  # parada > chegada
    assert v.goto(*here, 1e-6).status is GotoStatus.TIMEOUT                           # prazo > chegada
    fake.publish_pose = False                     # a pose para de chegar no meio do voo
    r = v.goto(here[0], here[1] + 30.0, here[2], 10.0)
    assert r.status is GotoStatus.ABORTED and 'pose local parada' in r.detail
    fake.publish_pose = True
    assert _until_ready(v) == ''
    assert v.land(20.0).status is GotoStatus.REACHED


def test_nan_pose_is_not_a_pose(rig):
    fake, v = rig(start=(math.nan, 0.0, 0.0))
    assert 'pose local inválida' in _until_ready(v, 1.0)
    assert v.takeoff(10.0, 5.0).status is GotoStatus.REJECTED and fake.mode_calls == 0


def test_no_pose_means_not_ready(rig):
    _fake, v = rig(publish_pose=False)
    assert 'sem pose local' in _until_ready(v, 1.0)
    assert all(math.isnan(c) for c in v.position())
    assert v.takeoff(10.0, 5.0).status is GotoStatus.REJECTED


def test_goto_guards(rig):
    _fake, v = rig()
    assert _until_ready(v) == ''
    assert 'veículo desarmou' in v.goto(-68.0, 0.0, 10.0, 5.0).detail
    assert 'fora da cerca' in v.goto(-68.0, 0.0, 500.0, 5.0).detail
    assert v.goto(-68.0, math.nan, 10.0, 5.0).status is GotoStatus.REJECTED
    for bad in (math.nan, 0.0, -1.0):
        assert v.goto(-68.0, 0.0, 10.0, bad).detail.startswith('prazo inválido')
        assert v.takeoff(10.0, bad).detail.startswith('prazo inválido')
        assert v.land(bad).detail.startswith('prazo inválido')


def test_stop_during_arming_aborts(rig):
    _fake, v = rig(refuse_arm=100)
    assert _until_ready(v) == ''
    t0 = time.monotonic()
    r = v.takeoff(10.0, 30.0, should_stop=lambda: time.monotonic() - t0 > 1.0)
    assert r.status is GotoStatus.ABORTED and time.monotonic() - t0 < 3.0


SITL = os.environ.get('SITL_BIN', os.path.expanduser('~/ardupilot_sitl/4.4.4/arducopter'))
APGZ = os.environ.get('ARDUPILOT_GAZEBO', os.path.expanduser('~/ardupilot_gazebo'))


@pytest.mark.skipif(not (os.path.exists(SITL) and shutil.which('nvidia-smi')
                         and os.path.exists(os.path.join(APGZ, 'build', 'libArduPilotPlugin.so'))),
                    reason='sem SITL, ardupilot_gazebo ou nvidia-smi')
def test_flight_with_sitl_and_mavros(tmp_path):
    busy = port_busy(tcp=[5760], udp=[9002])
    if busy:
        pytest.skip(f'portas em uso (outro SITL/launch rodando): {busy}')
    env = dict(os.environ, GZ_PARTITION='teste_c19', ROS_DOMAIN_ID='54')
    launch = subprocess.Popen(['ros2', 'launch', 'c19_mavros', 'voo_mavros.launch.py',
                               f'sitl_bin:={SITL}', f'ardupilot_gazebo:={APGZ}',
                               f'run_dir:={tmp_path}'],
                              stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                              start_new_session=True, env=env)
    check = None
    try:
        check = subprocess.Popen(['ros2', 'run', 'c19_mavros', 'flight_check', '--ros-args',
                                  '-p', 'use_sim_time:=true', '-p', 'ready_s:=90.0'],
                                 stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
                                 env=env, start_new_session=True)
        try:
            text = check.communicate(timeout=400)[0]
        except subprocess.TimeoutExpired:
            text = 'flight_check passou de 400 s'
        assert check.returncode == 0, text[-3000:]
        for step in ('decolar: chegou', 'ponto A: chegou', 'ponto B: chegou',
                     'pousar: chegou', 'no chão e desarmado'):
            assert step in text, text[-3000:]
    finally:
        try:
            if check is not None:
                check_stopped(check)              # o cliente também sai do jeito supervisionado
        finally:
            survivors = check_stopped(launch)     # o launch sai mesmo se o cliente falhar
    assert survivors == [], f'sobraram ao Ctrl+C: {survivors}'
    assert launch.returncode == 0
