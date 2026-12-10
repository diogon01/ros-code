"""Demonstração do cap. 5: o vento publicado com um perfil e assinado com outro.

Como o agendador de vento do porte, o publicador anuncia a velocidade UMA vez,
na partida, e fica no ar. Quem chega depois só recebe se os dois lados
combinarem TRANSIENT_LOCAL.

wind_pub --ros-args -p qos:=sensor|latched -p speed:=6.0
wind_sub --ros-args -p qos:=sensor|latched
"""
import signal

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import Float64

from c05_qos.profiles import LATCHED, SENSOR

PROFILES = {'sensor': SENSOR, 'latched': LATCHED}


class WindPub(Node):
    def __init__(self) -> None:
        super().__init__('wind_pub')
        qos = PROFILES[self.declare_parameter('qos', 'sensor').value]
        speed = float(self.declare_parameter('speed', 6.0).value)
        self._pub = self.create_publisher(Float64, 'wind_mps', qos)
        self._pub.publish(Float64(data=speed))
        self.get_logger().info(f'vento anunciado: {speed:.1f} m/s')


class WindSub(Node):
    def __init__(self) -> None:
        super().__init__('wind_sub')
        qos = PROFILES[self.declare_parameter('qos', 'sensor').value]
        self.create_subscription(Float64, 'wind_mps', self._on_wind, qos)

    def _on_wind(self, msg: Float64) -> None:
        self.get_logger().info(f'vento {msg.data:.1f} m/s')


def _run(factory) -> None:
    stop = []   # o tratador só anota o sinal; nada de trava dentro dele
    for sig in (signal.SIGINT, signal.SIGTERM):
        # O sinal só PEDE a parada; o laço sai entre um callback e outro.
        signal.signal(sig, lambda signum, frame: stop.append(signum))
    with rclpy.init(signal_handler_options=SignalHandlerOptions.NO):
        executor = SingleThreadedExecutor()
        executor.add_node(factory())
        while rclpy.ok() and not stop:
            executor.spin_once(timeout_sec=0.1)   # volta ao Python a cada 0,1 s
        executor.shutdown()


def wind_pub() -> None:
    _run(WindPub)


def wind_sub() -> None:
    _run(WindSub)
