"""Nó de estado do UAV (cap. 4): publica bateria e pose em nomes relativos."""
import signal

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import BatteryState

PERIOD_S = 0.5           # 2 Hz; vira parâmetro no capítulo 10
DRAIN_PER_TICK = 0.003   # fração da carga gasta a cada publicação


def drain(level: float, ticks: int = 1) -> float:
    """Carga depois de `ticks` publicações, sem passar de 0."""
    return max(0.0, level - DRAIN_PER_TICK * ticks)


class UavState(Node):
    def __init__(self) -> None:
        super().__init__('uav_state')
        self._battery_pub = self.create_publisher(BatteryState, 'battery', 10)
        self._pose_pub = self.create_publisher(PoseStamped, 'pose', 10)
        self._level = 1.0
        self._timer = self.create_timer(PERIOD_S, self._tick)

    def _tick(self) -> None:
        stamp = self.get_clock().now().to_msg()
        self._level = drain(self._level)

        battery = BatteryState()
        battery.header.stamp = stamp
        battery.percentage = self._level
        battery.present = True
        self._battery_pub.publish(battery)

        pose = PoseStamped()
        pose.header.stamp = stamp
        pose.header.frame_id = 'map'
        pose.pose.position.z = 10.0      # pairando a 10 m, ainda sem corpo
        pose.pose.orientation.w = 1.0
        self._pose_pub.publish(pose)


def main(args=None) -> None:
    stop = []   # o tratador só anota o sinal; nada de trava dentro dele
    for sig in (signal.SIGINT, signal.SIGTERM):
        # O sinal só PEDE a parada; o laço sai entre um callback e outro.
        signal.signal(sig, lambda signum, frame: stop.append(signum))
    with rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO):
        executor = SingleThreadedExecutor()
        executor.add_node(UavState())
        while rclpy.ok() and not stop:
            executor.spin_once(timeout_sec=0.1)   # volta ao Python a cada 0,1 s
        executor.shutdown()


if __name__ == '__main__':
    main()
