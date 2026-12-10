"""Nó mínimo do modelo de capítulo: publica o estado do robô em um tópico.

Identificadores em inglês, iguais no repositório PT e no EN; só comentários,
docstrings e README são traduzidos.
"""
import signal

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import String


def status_text(count: int) -> str:
    """Regra pura, testável sem ROS: o texto que o nó publica no ciclo `count`."""
    return f"uav1 alive #{count}"


class HelloNode(Node):
    def __init__(self) -> None:
        super().__init__("hello")
        self.declare_parameter("period_s", 0.5)
        period = self.get_parameter("period_s").value
        self._pub = self.create_publisher(String, "status", 10)
        self._count = 0
        self._timer = self.create_timer(period, self._tick)

    def _tick(self) -> None:
        self._count += 1
        msg = String()
        msg.data = status_text(self._count)
        self._pub.publish(msg)


def main(args=None) -> None:
    stop = []   # o tratador só anota o sinal; nada de trava dentro dele
    for sig in (signal.SIGINT, signal.SIGTERM):
        # O sinal só PEDE a parada; o laço sai entre um callback e outro.
        signal.signal(sig, lambda signum, frame: stop.append(signum))
    with rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO):
        executor = SingleThreadedExecutor()
        executor.add_node(HelloNode())
        while rclpy.ok() and not stop:
            executor.spin_once(timeout_sec=0.1)   # volta ao Python a cada 0,1 s
        executor.shutdown()


if __name__ == '__main__':
    main()
