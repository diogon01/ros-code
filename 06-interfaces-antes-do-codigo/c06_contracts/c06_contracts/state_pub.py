"""Publica o estado do UAV com a interface própria, a 1 Hz, em `state` (cap. 6)."""
import signal

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from uav_interfaces.msg import UavState

from c06_contracts.state import make_state


class StatePub(Node):
    def __init__(self) -> None:
        super().__init__('state_pub')
        self._pub = self.create_publisher(UavState, 'state', 10)
        self.create_timer(1.0, self._tick)

    def _tick(self) -> None:
        msg = make_state('uav1', UavState.STATE_IDLE, 0.97, (0.0, 0.0, 10.0))
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'map'
        self._pub.publish(msg)


def main(args=None) -> None:
    stop = []   # o tratador só anota o sinal; nada de trava dentro dele
    for sig in (signal.SIGINT, signal.SIGTERM):
        # O sinal só PEDE a parada; o laço sai entre um callback e outro.
        signal.signal(sig, lambda signum, frame: stop.append(signum))
    with rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO):
        executor = SingleThreadedExecutor()
        executor.add_node(StatePub())
        while rclpy.ok() and not stop:
            executor.spin_once(timeout_sec=0.1)   # volta ao Python a cada 0,1 s
        executor.shutdown()


if __name__ == '__main__':
    main()
