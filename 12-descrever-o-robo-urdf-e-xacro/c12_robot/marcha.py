"""Marcha do cão (cap. 12): publica o ângulo das 12 juntas em /joint_states.

Sem simulador e sem motor: é o que um controlador de juntas publicaria. O
robot_state_publisher junta esses ângulos com o URDF e calcula onde cada parte
do robô está (a árvore de frames). A marcha é um trote: as pernas em diagonal
(frente esquerda com trás direita) se movem juntas.
"""
import math
import signal

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import JointState

PERNAS = ('fe', 'fd', 'te', 'td')
FASE = {'fe': 0.0, 'td': 0.0, 'fd': math.pi, 'te': math.pi}   # pares diagonais
JUNTAS = [f'{p}_{j}' for p in PERNAS for j in ('abducao', 'quadril', 'joelho')]


def angulos(t: float, passos_por_s: float = 1.0) -> dict:
    """Ângulo (rad) de cada junta no instante t, dentro dos limites do URDF."""
    out = {}
    for p in PERNAS:
        fase = 2 * math.pi * passos_por_s * t + FASE[p]
        out[f'{p}_abducao'] = 0.0
        out[f'{p}_quadril'] = 0.3 + 0.25 * math.sin(fase)
        out[f'{p}_joelho'] = -0.8 - 0.3 * max(0.0, math.sin(fase))   # dobra ao levantar
    return out


class Marcha(Node):
    def __init__(self) -> None:
        super().__init__('marcha')
        self.declare_parameter('passos_por_s', 1.0)
        self._pub = self.create_publisher(JointState, 'joint_states', 10)
        self._t0 = self.get_clock().now()
        self._timer = self.create_timer(1.0 / 30.0, self._tick)    # 30 Hz

    def _tick(self) -> None:
        now = self.get_clock().now()
        t = (now - self._t0).nanoseconds * 1e-9
        a = angulos(t, self.get_parameter('passos_por_s').value)
        msg = JointState()
        msg.header.stamp = now.to_msg()
        msg.name = JUNTAS
        msg.position = [a[n] for n in JUNTAS]
        self._pub.publish(msg)


def main(args=None) -> None:
    stop = []
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda signum, frame: stop.append(signum))
    with rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO):
        executor = SingleThreadedExecutor()
        executor.add_node(Marcha())
        while rclpy.ok() and not stop:
            executor.spin_once(timeout_sec=0.1)
        executor.shutdown()


if __name__ == '__main__':
    main()
