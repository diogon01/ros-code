"""Cap. 20: o portão de estabilidade, testado sem simulador (relógio de mentira)."""
import math
from types import SimpleNamespace as NS

import pytest

from c20_mission.mission import settle, tilt_deg

CFG = dict(max_tilt=2.0, max_speed=0.2, hold=1.0, timeout=10.0)


def quat_roll(deg):
    h = math.radians(deg) / 2
    return NS(x=math.sin(h), y=0.0, z=0.0, w=math.cos(h))


def test_tilt_deg():
    assert tilt_deg(NS(x=0.0, y=0.0, z=0.0, w=1.0)) == pytest.approx(0.0)
    assert tilt_deg(quat_roll(5.0)) == pytest.approx(5.0, abs=1e-6)
    h = math.radians(90) / 2                      # guinada pura não inclina
    assert tilt_deg(NS(x=0.0, y=0.0, z=math.sin(h), w=math.cos(h))) == pytest.approx(0.0, abs=1e-6)


class Clock:
    def __init__(self):
        self.t = 0.0

    def __call__(self):
        return self.t

    def sleep(self, dt):
        self.t += dt


class FakeVehicle:
    """Trajetória por função do tempo: posição e rolagem; `problem` simula perda de telemetria."""

    def __init__(self, clock, pos, roll, problem=lambda t: '', pose_t=lambda t: t, quat=None):
        self.clock, self.pos, self.roll, self.problem = clock, pos, roll, problem
        self.pose_t, self.quat = pose_t, quat

    def sample(self):
        t = self.clock()
        q = self.quat(t) if self.quat else quat_roll(self.roll(t))
        return {'t': t, 'pose_t': self.pose_t(t), 'pose': NS(pose=NS(orientation=q))}

    def flying_problem(self, s):
        return self.problem(s['t'])

    def map_position(self, s):
        return self.pos(s['t'])


def run(v, clock, stop=lambda: False, **kw):
    return settle(v, stop, **{**CFG, **kw}, clock=clock, sleep=clock.sleep)


def test_settles_after_braking():
    c = Clock()
    # freia até t=2 s (1 m/s, inclinado 8°), depois parado e nivelado
    v = FakeVehicle(c, lambda t: (min(t, 2.0), 0.0, 20.0), lambda t: 8.0 if t < 2.0 else 0.3)
    why, info = run(v, c)
    assert why == '' and 'estável em' in info
    assert 3.0 <= c.t <= 3.7                     # 2 s freando + janela de 0,5 s + 1 s parado


def test_tilted_hover_never_settles():
    c = Clock()
    v = FakeVehicle(c, lambda t: (0.0, 0.0, 20.0), lambda t: 5.0)   # parado, mas inclinado
    why, _ = run(v, c)
    assert why.startswith('não estabilizou em 10 s') and 'inclinação 5.0°' in why


def test_precedence_stop_and_link():
    c = Clock()
    v = FakeVehicle(c, lambda t: (0.0, 0.0, 20.0), lambda t: 0.0,
                    problem=lambda t: 'pose local parada há 1.1 s' if t > 0.5 else '')
    assert run(v, c)[0] == 'no voo: pose local parada há 1.1 s'
    c2 = Clock()
    v2 = FakeVehicle(c2, lambda t: (0.0, 0.0, 20.0), lambda t: 0.0)
    assert run(v2, c2, stop=lambda: True)[0] == 'parada pedida'      # parada vence tudo


def test_nan_attitude_and_bad_params_never_pass():
    assert math.isnan(tilt_deg(NS(x=math.nan, y=0.0, z=0.0, w=1.0)))
    assert math.isnan(tilt_deg(NS(x=0.0, y=0.0, z=0.0, w=0.0)))       # não unitário
    c = Clock()
    v = FakeVehicle(c, lambda t: (0.0, 0.0, 20.0), lambda t: 0.0,
                    quat=lambda t: NS(x=math.nan, y=0.0, z=0.0, w=1.0))
    assert run(v, c)[0].startswith('não estabilizou')
    for bad in (math.nan, 0.0, -1.0):
        assert 'parâmetro do portão inválido' in run(v, Clock(), timeout=bad)[0]


def test_cached_pose_does_not_count_as_stopped():
    c = Clock()
    # a mesma pose do cache o tempo todo (o adaptador ainda a acha fresca): sem
    # amostras novas, não há velocidade medida, e o portão não fecha
    v = FakeVehicle(c, lambda t: (0.0, 0.0, 20.0), lambda t: 0.0, pose_t=lambda t: 0.0)
    assert run(v, c)[0].startswith('não estabilizou')


def test_back_and_forth_is_movement():
    c = Clock()
    # vai e volta 0,5 m a cada 0,25 s: o deslocamento líquido na janela é ~zero
    v = FakeVehicle(c, lambda t: (0.5 * (int(t / 0.25) % 2), 0.0, 20.0), lambda t: 0.0)
    why, _ = run(v, c)
    assert why.startswith('não estabilizou'), why


def test_timeout_wins_at_the_exact_deadline():
    # primeiro, quando o critério fecharia com prazo folgado...
    c = Clock()
    v = FakeVehicle(c, lambda t: (0.0, 0.0, 20.0), lambda t: 0.0)
    assert run(v, c, hold=1.0, timeout=10.0)[0] == ''
    closes_at = c()
    # ...depois, com o prazo vencendo exatamente nesse instante: vence o prazo
    c = Clock()
    v = FakeVehicle(c, lambda t: (0.0, 0.0, 20.0), lambda t: 0.0)
    assert run(v, c, hold=1.0, timeout=closes_at)[0].startswith('não estabilizou')


def test_gap_in_telemetry_restarts_the_count():
    c = Clock()
    # parado o tempo todo, mas a pose some (mesmo carimbo) entre 1,0 e 1,6 s:
    # a contagem recomeça depois do buraco, e não fecha antes de 1,6 + janela + hold
    v = FakeVehicle(c, lambda t: (0.0, 0.0, 20.0), lambda t: 0.0,
                    pose_t=lambda t: 1.0 if 1.0 <= t < 1.6 else t)
    why, _ = run(v, c, hold=1.0, timeout=10.0)
    assert why == ''
    assert c() >= 1.6 + 0.4 + 1.0
