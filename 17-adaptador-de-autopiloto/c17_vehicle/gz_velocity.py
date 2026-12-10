"""Veículo sobre o simulador do cap. 15, sem autopiloto (cap. 17).

Lê a pose em /uavN/ground_truth/odom (world; o launch publica map = world) e
comanda /uavN/cmd_vel, que o VelocityControl do Gazebo interpreta no frame do
CORPO (cap. 15). Controle proporcional com velocidade máxima. Prazo de parede.
Sai de qualquer voo mandando velocidade zero: o último comando fica valendo.

Hipótese: o UAV do cap. 15 fica nivelado (sem gravidade, só velocidade), então
girar o erro só pelo yaw basta. Num multirrotor de verdade, com rolagem e
arfagem, essa conversão é do autopiloto. Pouso: fora do escopo deste backend,
que não tem solo nem autopiloto; `land` recusa.
"""
import math
import threading
import time

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.callback_groups import ReentrantCallbackGroup

from c17_vehicle.vehicle import GotoResult, GotoStatus, Never, Vehicle, bad_timeout


def yaw_of(q) -> float:
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def world_to_body(vx, vy, yaw):
    """Gira uma velocidade do mundo para o corpo (só em torno de z)."""
    c, s = math.cos(yaw), math.sin(yaw)
    return c * vx + s * vy, -s * vx + c * vy


class GzVelocityVehicle(Vehicle):
    backend = 'gazebo (velocidade)'

    def __init__(self, node, uav: str, vmax=3.0, gain=0.8, tol=0.3, rate_hz=20.0,
                 fence=((-300.0, -300.0, 0.5), (300.0, 300.0, 120.0))):
        self.node, self.uav = node, uav
        self.vmax, self.gain, self.tol, self.period = vmax, gain, tol, 1.0 / rate_hz
        self.fence = fence
        self._lock = threading.Lock()
        self._odom, self._odom_wall = None, 0.0
        group = ReentrantCallbackGroup()
        node.create_subscription(Odometry, f'/{uav}/ground_truth/odom', self._on_odom, 10,
                                 callback_group=group)
        self._pub = node.create_publisher(Twist, f'/{uav}/cmd_vel', 10)

    def _on_odom(self, msg):
        with self._lock:
            self._odom, self._odom_wall = msg, time.monotonic()

    def _pose(self):
        with self._lock:
            return self._odom, time.monotonic() - self._odom_wall

    def ready(self) -> str:
        odom, age = self._pose()
        if odom is None:
            return f'sem odometria em /{self.uav}/ground_truth/odom'
        if age > 1.0:
            return f'odometria parada há {age:.1f} s'
        return ''

    def position(self):
        odom, _ = self._pose()
        if odom is None:
            return (math.nan, math.nan, math.nan)
        p = odom.pose.pose.position
        return (p.x, p.y, p.z)

    def battery(self) -> float:
        return math.nan                     # sem autopiloto, sem bateria (Parte IV)

    def hold(self) -> None:
        self._pub.publish(Twist())

    def _inside(self, p) -> bool:
        lo, hi = self.fence
        return all(lo[i] <= p[i] <= hi[i] for i in range(3))

    def _fly(self, target, timeout_s, should_stop) -> GotoResult:
        deadline = time.monotonic() + timeout_s
        try:
            while True:
                odom, age = self._pose()
                if odom is None or age > 1.0:
                    return GotoResult(GotoStatus.ABORTED, detail='odometria perdida no voo')
                p = odom.pose.pose.position
                err = (target[0] - p.x, target[1] - p.y, target[2] - p.z)
                d = math.sqrt(sum(e * e for e in err))
                if should_stop():
                    return GotoResult(GotoStatus.ABORTED, d, 'parada pedida')
                if time.monotonic() >= deadline:
                    return GotoResult(GotoStatus.TIMEOUT, d, f'{timeout_s:.1f} s sem chegar')
                if d <= self.tol:
                    return GotoResult(GotoStatus.REACHED, d)
                k = min(self.gain, self.vmax / d)          # satura em vmax
                bx, by = world_to_body(k * err[0], k * err[1], yaw_of(odom.pose.pose.orientation))
                cmd = Twist()
                cmd.linear.x, cmd.linear.y, cmd.linear.z = bx, by, k * err[2]
                self._pub.publish(cmd)
                time.sleep(self.period)
        finally:
            self.hold()

    def goto(self, x, y, z, timeout_s, should_stop=Never) -> GotoResult:
        if bad_timeout(timeout_s):
            return GotoResult(GotoStatus.REJECTED, detail=bad_timeout(timeout_s))
        if not all(math.isfinite(v) for v in (x, y, z)):
            return GotoResult(GotoStatus.REJECTED, detail='coordenada não finita')
        if not self._inside((x, y, z)):
            return GotoResult(GotoStatus.REJECTED, detail=f'({x:.1f}, {y:.1f}, {z:.1f}) fora da cerca')
        return self._fly((x, y, z), timeout_s, should_stop)

    def land(self, timeout_s, should_stop=Never) -> GotoResult:
        return GotoResult(GotoStatus.REJECTED,
                          detail='pouso fora do escopo: sem autopiloto e sem solo (Parte IV)')
