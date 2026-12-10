"""Variante gerenciada do nó de estado do cap. 4 (cap. 11).

Mesmo nome (`uav_state`), mesmos tópicos (`battery`, `pose`), mas só publica
depois de configurado e ativado de fora. O nó que o resto do livro usa continua
sendo o simples, do cap. 4.

    unconfigured --configure--> inactive --activate--> active
         ^                        |  ^                   |
         +--------cleanup---------+  +----deactivate-----+
"""
import math
import signal
import sys

from geometry_msgs.msg import PoseStamped
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.lifecycle import LifecycleNode, LifecycleState, TransitionCallbackReturn
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import BatteryState


def check_params(period_s: float, drain_per_tick: float) -> str:
    """Devolve '' se os parâmetros fazem sentido, ou o motivo."""
    if not (math.isfinite(period_s) and period_s > 0.0):
        return 'period_s precisa ser positivo'
    if not (math.isfinite(drain_per_tick) and 0.0 <= drain_per_tick <= 1.0):
        return 'drain_per_tick precisa estar entre 0 e 1'
    return ''


class ManagedUavState(LifecycleNode):
    def __init__(self, **kwargs) -> None:
        super().__init__('uav_state', **kwargs)
        # Parâmetros existem desde o começo; só são lidos ao configurar.
        self.declare_parameter('period_s', 0.5)
        self.declare_parameter('drain_per_tick', 0.003)
        self._battery_pub = None
        self._pose_pub = None
        self._timer = None
        self._level = 1.0

    # --- transições -------------------------------------------------------
    def on_configure(self, state: LifecycleState) -> TransitionCallbackReturn:
        self._period = float(self.get_parameter('period_s').value)
        self._drain = float(self.get_parameter('drain_per_tick').value)
        why = check_params(self._period, self._drain)
        if why:
            self.get_logger().error(f'configuração recusada: {why}')
            return TransitionCallbackReturn.FAILURE      # volta para unconfigured
        self._battery_pub = self.create_lifecycle_publisher(BatteryState, 'battery', 10)
        self._pose_pub = self.create_lifecycle_publisher(PoseStamped, 'pose', 10)
        self._level = 1.0
        self.get_logger().info(f'configurado: {1 / self._period:.0f} Hz')
        return TransitionCallbackReturn.SUCCESS

    def on_activate(self, state: LifecycleState) -> TransitionCallbackReturn:
        self._timer = self.create_timer(self._period, self._tick)
        self.get_logger().info('ativo: publicando')
        return super().on_activate(state)                # liga os publicadores

    def on_deactivate(self, state: LifecycleState) -> TransitionCallbackReturn:
        self.destroy_timer(self._timer)                  # sem timer, nada anda parado
        self._timer = None
        self.get_logger().info(f'inativo: bateria parada em {self._level:.3f}')
        return super().on_deactivate(state)              # desliga os publicadores

    def _release(self) -> None:
        """Desfaz o que configure e activate criaram (vale para cleanup e shutdown)."""
        if self._timer is not None:
            self.destroy_timer(self._timer)
            self._timer = None
        for pub in (self._battery_pub, self._pose_pub):
            if pub is not None:
                self.destroy_lifecycle_publisher(pub)   # sai também da lista gerenciada
        self._battery_pub = self._pose_pub = None

    def on_cleanup(self, state: LifecycleState) -> TransitionCallbackReturn:
        self._release()
        self.get_logger().info('limpo: de volta a unconfigured')
        return TransitionCallbackReturn.SUCCESS

    def on_shutdown(self, state: LifecycleState) -> TransitionCallbackReturn:
        self._release()
        self.get_logger().info('finalizado')
        return TransitionCallbackReturn.SUCCESS

    # --- trabalho ---------------------------------------------------------
    def _tick(self) -> None:
        stamp = self.get_clock().now().to_msg()
        self._level = max(0.0, round(self._level - self._drain, 6))

        battery = BatteryState()
        battery.header.stamp = stamp
        battery.percentage = self._level
        battery.present = True
        self._battery_pub.publish(battery)   # inativo: descartada em silêncio

        pose = PoseStamped()
        pose.header.stamp = stamp
        pose.header.frame_id = 'map'
        pose.pose.position.z = 10.0
        pose.pose.orientation.w = 1.0
        self._pose_pub.publish(pose)


def main(args=None) -> int:
    stop = []
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda signum, frame: stop.append(signum))
    with rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO):
        node = ManagedUavState()
        executor = SingleThreadedExecutor()
        executor.add_node(node)
        while rclpy.ok() and not stop:
            executor.spin_once(timeout_sec=0.1)
        executor.shutdown()
        node.destroy_node()
    return 0


if __name__ == '__main__':
    sys.exit(main())
