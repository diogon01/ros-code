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
from rcl_interfaces.msg import SetParametersResult
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import JointState

PERNAS = ('fe', 'fd', 'te', 'td')
FASE = {'fe': 0.0, 'td': 0.0, 'fd': math.pi, 'te': math.pi}   # pares diagonais
JUNTAS = [f'{p}_{j}' for p in PERNAS for j in ('abducao', 'quadril', 'joelho')]


MAX_PASSOS_POR_S = 5.0   # teto com folga: o joelho chega a 9,42 rad/s; o limite do URDF é 10 rad/s


def angulos_na_fase(fase_base: float) -> dict:
    """Ângulo (rad) de cada junta para uma fase da marcha, dentro dos limites do URDF."""
    out = {}
    for p in PERNAS:
        fase = fase_base + FASE[p]
        out[f'{p}_abducao'] = 0.0
        out[f'{p}_quadril'] = 0.3 + 0.25 * math.sin(fase)
        out[f'{p}_joelho'] = -0.8 - 0.3 * max(0.0, math.sin(fase))   # dobra ao levantar
    return out


def angulos(t: float, passos_por_s: float = 1.0) -> dict:
    """Ângulos no instante t, com frequência constante."""
    return angulos_na_fase(2 * math.pi * passos_por_s * t)


def frequencia_valida(f) -> bool:
    """Finita, positiva e baixa o bastante para as juntas respeitarem a velocidade do URDF."""
    return isinstance(f, (int, float)) and math.isfinite(f) and 0.0 < f <= MAX_PASSOS_POR_S


class Marcha(Node):
    def __init__(self) -> None:
        super().__init__('marcha')
        self.declare_parameter('passos_por_s', 1.0)
        f = self.get_parameter('passos_por_s').value
        if not frequencia_valida(f):
            raise ValueError(f'passos_por_s={f!r} fora de (0, {MAX_PASSOS_POR_S}]')
        # Valor inválido em execução é recusado: o parâmetro nem muda.
        self.add_on_set_parameters_callback(self._recusa_invalida)
        self._pub = self.create_publisher(JointState, 'joint_states', 10)
        self._fase = 0.0
        self._ultimo = self.get_clock().now()
        self._timer = self.create_timer(1.0 / 30.0, self._tick)    # 30 Hz

    def _recusa_invalida(self, params) -> SetParametersResult:
        for p in params:
            if p.name == 'passos_por_s' and not frequencia_valida(p.value):
                motivo = f'passos_por_s={p.value!r} fora de (0, {MAX_PASSOS_POR_S}]'
                self.get_logger().warning(f'{motivo}; recusado')
                return SetParametersResult(successful=False, reason=motivo)
        return SetParametersResult(successful=True)

    def _frequencia(self) -> float:
        return float(self.get_parameter('passos_por_s').value)

    def _tick(self) -> None:
        now = self.get_clock().now()
        dt = (now - self._ultimo).nanoseconds * 1e-9
        self._ultimo = now
        # A fase acumula: mudar a frequência no meio não faz a perna saltar.
        self._fase += 2 * math.pi * self._frequencia() * max(0.0, dt)
        a = angulos_na_fase(self._fase)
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
