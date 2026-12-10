"""A cena do cap. 23: um publicador de pose e dois assinantes, um deles mudo.

    ros2 run c23_diag publicador   (pose a 10 Hz em /uav1/pose, BEST_EFFORT, como sensor)
    ros2 run c23_diag assinante --ros-args -p nome:=captura -p confiavel:=true

O assinante conta o que recebe e diz, a cada 2 s, quantas mensagens chegaram.
Nenhum dos dois sabe do outro, e nenhum dá erro: o sintoma é só o silêncio.
"""
import sys

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy

TOPIC = '/uav1/pose'


def qos(reliable: bool) -> QoSProfile:
    return QoSProfile(depth=5, reliability=ReliabilityPolicy.RELIABLE if reliable
                      else ReliabilityPolicy.BEST_EFFORT)


class Publicador(Node):
    def __init__(self):
        super().__init__('publicador')
        self.pub = self.create_publisher(PoseStamped, TOPIC, qos(False))
        self.n = 0
        self.create_timer(0.1, self.tick)

    def tick(self):
        m = PoseStamped()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = 'map'
        m.pose.position.z = 20.0
        m.pose.orientation.w = 1.0
        self.pub.publish(m)
        self.n += 1


class Assinante(Node):
    def __init__(self):
        super().__init__('assinante')
        self.nome = self.declare_parameter('nome', 'assinante').value
        confiavel = self.declare_parameter('confiavel', False).value
        self.n = 0
        self.create_subscription(PoseStamped, TOPIC, self.on_pose, qos(confiavel))
        self.create_timer(2.0, self.report)
        self.get_logger().info(f'{self.nome}: assinando {TOPIC} '
                               f'({"RELIABLE" if confiavel else "BEST_EFFORT"})')

    def on_pose(self, _m):
        self.n += 1

    def report(self):
        self.get_logger().info(f'{self.nome}: {self.n} poses até agora')


def _run(cls) -> int:
    rclpy.init()
    node = cls()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


def publicador() -> int:
    return _run(Publicador)


def assinante() -> int:
    return _run(Assinante)


if __name__ == '__main__':
    sys.exit(publicador())
