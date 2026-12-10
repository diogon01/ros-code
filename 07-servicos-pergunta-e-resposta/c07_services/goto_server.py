"""Servidor do GotoWaypoint (cap. 7): um UAV simulado que 'chega' na hora.

O parâmetro delay_s faz o servidor demorar para responder. Ele dorme DENTRO do
callback de propósito: é o servidor lento que o cliente precisa tolerar, e o
mau hábito que o capítulo 8 explica.
"""
import signal
import time

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from uav_interfaces.srv import GotoWaypoint

MAX_ALT_M = 50.0     # teto do setor; vira parâmetro no capítulo 10


def reachable(z: float) -> bool:
    return 0.0 < z <= MAX_ALT_M


class GotoServer(Node):
    def __init__(self, **kwargs) -> None:
        super().__init__('goto_server', **kwargs)
        self._delay = float(self.declare_parameter('delay_s', 0.0).value)
        self.create_service(GotoWaypoint, 'goto', self._on_goto)

    def _on_goto(self, req, resp):
        if self._delay:
            time.sleep(self._delay)
        if not reachable(req.z):
            self.get_logger().warning(f'altitude fora do setor: {req.z:.1f} m')
            resp.reached, resp.err_m = False, -1.0
            return resp
        resp.reached = True
        resp.x, resp.y, resp.z, resp.err_m = req.x, req.y, req.z, 0.0
        self.get_logger().info(f'chegou a ({req.x:.1f}, {req.y:.1f}, {req.z:.1f})')
        return resp


def main(args=None) -> None:
    stop = []   # o tratador só anota o sinal; nada de trava dentro dele
    for sig in (signal.SIGINT, signal.SIGTERM):
        # O sinal só PEDE a parada; o laço sai entre um callback e outro.
        signal.signal(sig, lambda signum, frame: stop.append(signum))
    with rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO):
        executor = SingleThreadedExecutor()
        executor.add_node(GotoServer())
        while rclpy.ok() and not stop:
            executor.spin_once(timeout_sec=0.1)   # volta ao Python a cada 0,1 s
        executor.shutdown()


if __name__ == '__main__':
    main()
