"""Assinante (cap. 4): avisa quando a bateria do UAV fica abaixo do limite."""
import signal

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import BatteryState

LOW = 0.95   # limite alto de propósito, para o aviso aparecer em segundos


class BatteryWatch(Node):
    def __init__(self) -> None:
        super().__init__('battery_watch')
        self._warned = False
        self.create_subscription(BatteryState, 'battery', self._on_battery, 10)

    def _on_battery(self, msg: BatteryState) -> None:
        if msg.percentage < LOW and not self._warned:
            self.get_logger().warning(f'bateria em {msg.percentage:.1%}')
            self._warned = True


def main(args=None) -> None:
    stop = []   # o tratador só anota o sinal; nada de trava dentro dele
    for sig in (signal.SIGINT, signal.SIGTERM):
        # O sinal só PEDE a parada; o laço sai entre um callback e outro.
        signal.signal(sig, lambda signum, frame: stop.append(signum))
    with rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO):
        executor = SingleThreadedExecutor()
        executor.add_node(BatteryWatch())
        while rclpy.ok() and not stop:
            executor.spin_once(timeout_sec=0.1)   # volta ao Python a cada 0,1 s
        executor.shutdown()


if __name__ == '__main__':
    main()
