"""Veículo cinemático, sem ROS e sem simulador (cap. 17): para testar a missão.

Anda em linha reta até o ponto, a `speed` m/s, em passos de `dt` segundos de
um relógio próprio. `time_scale` divide o tempo de parede gasto por passo
(0 = instantâneo, para testes). A cerca (`fence`) recusa pontos fora da caixa,
como um autopiloto recusaria um ponto fora da geocerca.
"""
import math
import time

from c17_vehicle.vehicle import GotoResult, GotoStatus, Never, Vehicle, bad_timeout


class KinematicVehicle(Vehicle):
    backend = 'cinemático'

    def __init__(self, start=(0.0, 0.0, 0.0), speed=5.0, dt=0.05, tol=0.2,
                 fence=((-1e3, -1e3, 0.0), (1e3, 1e3, 120.0)), drain_per_m=0.0005,
                 ground_z=0.0, time_scale=0.0):
        self.pos = tuple(float(v) for v in start)
        self.speed, self.dt, self.tol = speed, dt, tol
        self.fence, self.drain, self.ground_z = fence, drain_per_m, ground_z
        self.time_scale = time_scale
        self.charge, self.sim_time = 1.0, 0.0

    def ready(self) -> str:
        return '' if self.charge > 0.0 else 'bateria vazia'

    def position(self):
        return self.pos

    def battery(self) -> float:
        return round(self.charge, 6)

    def _inside(self, p) -> bool:
        lo, hi = self.fence
        return all(lo[i] <= p[i] <= hi[i] for i in range(3))

    def _fly(self, target, timeout_s, should_stop) -> GotoResult:
        start = self.sim_time
        while True:
            d = math.dist(self.pos, target)
            if should_stop():
                return GotoResult(GotoStatus.ABORTED, d, 'parada pedida')
            if self.sim_time - start >= timeout_s:
                return GotoResult(GotoStatus.TIMEOUT, d, f'{timeout_s:.1f} s sem chegar')
            if d <= self.tol:
                return GotoResult(GotoStatus.REACHED, d)
            step = min(d, self.speed * self.dt)
            self.pos = tuple(p + (t - p) * step / d for p, t in zip(self.pos, target))
            self.charge = max(0.0, self.charge - self.drain * step)
            self.sim_time += self.dt
            if self.time_scale:
                time.sleep(self.dt / self.time_scale)

    def goto(self, x, y, z, timeout_s, should_stop=Never) -> GotoResult:
        if bad_timeout(timeout_s):
            return GotoResult(GotoStatus.REJECTED, detail=bad_timeout(timeout_s))
        if not all(math.isfinite(v) for v in (x, y, z)):
            return GotoResult(GotoStatus.REJECTED, detail='coordenada não finita')
        if not self._inside((x, y, z)):
            return GotoResult(GotoStatus.REJECTED, detail=f'({x:.1f}, {y:.1f}, {z:.1f}) fora da cerca')
        return self._fly((float(x), float(y), float(z)), timeout_s, should_stop)

    def land(self, timeout_s, should_stop=Never) -> GotoResult:
        if bad_timeout(timeout_s):
            return GotoResult(GotoStatus.REJECTED, detail=bad_timeout(timeout_s))
        x, y, _ = self.pos
        return self._fly((x, y, self.ground_z), timeout_s, should_stop)
