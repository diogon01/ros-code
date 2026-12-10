"""Árvore de frames multi-UAV (cap. 15). Porte para ROS 2 do iod_tf_broadcaster.py
do TCC (ros_iod/scripts), que no ramo ros2-lyrical continuava em ROS 1.

    world -> uavN/base_link       dinâmico, da odometria de referência
    uavN/base_link -> uavN/gimbal_link   dinâmico, do ângulo REAL do tilt
    uavN/base_link -> uavN/rotor_0..3    estáticos (offsets do airframe iris)
    uavN/gimbal_link -> uavN/camera_link estático
    uavN/camera_link -> uavN/camera_optical  estático (convenção óptica da REP 103:
        z para a frente, x para a direita, y para baixo; é o frame_id da imagem)

Parâmetro `stamp`: 'odom' (padrão) carimba cada transformação com o tempo da
mensagem que a originou; 'wall' carimba com o relógio da parede, o erro que a
falha controlada do capítulo reproduz.
"""
import math
import signal
import sys
import time

from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import JointState
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

ARM = 0.13
ROTORS = {'rotor_0': (ARM, -ARM, 0.02), 'rotor_1': (-ARM, ARM, 0.02),
          'rotor_2': (ARM, ARM, 0.02), 'rotor_3': (-ARM, -ARM, 0.02)}
GIMBAL = (0.3, 0.0, -0.1)          # mesma pose do gimbal_link no uav_dyn.sdf.in
# camera_link (x frente, y esquerda, z cima) -> óptico: roll -90°, yaw -90°
OPTICAL = (-0.5, 0.5, -0.5, 0.5)
GIMBAL_PERIOD_NS = 33_000_000      # ~30 Hz: o JointStatePublisher manda a cada passo (1 kHz)


def tf(parent, child, xyz, quat=(0.0, 0.0, 0.0, 1.0)) -> TransformStamped:
    t = TransformStamped()
    t.header.frame_id, t.child_frame_id = parent, child
    t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = xyz
    (t.transform.rotation.x, t.transform.rotation.y,
     t.transform.rotation.z, t.transform.rotation.w) = quat
    return t


def tilt_quat(angle: float) -> tuple:
    """Rotação em torno de Y do corpo (positivo = câmera para baixo)."""
    return (0.0, math.sin(angle / 2), 0.0, math.cos(angle / 2))


class FrameBroadcaster(Node):
    def __init__(self):
        super().__init__('frames')
        self.uavs = self.declare_parameter('uavs', ['uav1']).value
        self.stamp_mode = self.declare_parameter('stamp', 'odom').value
        if self.stamp_mode not in ('odom', 'wall'):
            raise ValueError("stamp precisa ser 'odom' ou 'wall'")
        self.br = TransformBroadcaster(self)
        self.last_gimbal = {}
        statics = []
        for u in self.uavs:
            statics += [tf(f'{u}/base_link', f'{u}/{name}', xyz) for name, xyz in ROTORS.items()]
            statics.append(tf(f'{u}/gimbal_link', f'{u}/camera_link', (0.0, 0.0, 0.0)))
            statics.append(tf(f'{u}/camera_link', f'{u}/camera_optical', (0.0, 0.0, 0.0), OPTICAL))
            self.create_subscription(Odometry, f'/{u}/ground_truth/odom',
                                     lambda m, u=u: self._on_odom(u, m), 10)
            self.create_subscription(JointState, f'/{u}/gimbal/joint_states',
                                     lambda m, u=u: self._on_joints(u, m), 10)
        now = self.get_clock().now().to_msg()
        for s in statics:
            s.header.stamp = now
        StaticTransformBroadcaster(self).sendTransform(statics)   # QoS transient_local
        self.get_logger().info(f'árvore de {len(self.uavs)} UAV(s), carimbo: {self.stamp_mode}')

    def _stamp(self, msg_stamp):
        if self.stamp_mode == 'odom':
            return msg_stamp
        ns = time.time_ns()
        return rclpy.time.Time(nanoseconds=ns).to_msg()

    def _on_odom(self, u, msg: Odometry):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        t = tf(msg.header.frame_id, msg.child_frame_id, (p.x, p.y, p.z), (q.x, q.y, q.z, q.w))
        t.header.stamp = self._stamp(msg.header.stamp)
        self.br.sendTransform(t)

    def _on_joints(self, u, msg: JointState):
        if 'tilt_joint' not in msg.name:
            return
        stamp_ns = rclpy.time.Time.from_msg(msg.header.stamp).nanoseconds
        if stamp_ns - self.last_gimbal.get(u, -GIMBAL_PERIOD_NS) < GIMBAL_PERIOD_NS:
            return                                 # tempo simulado, não de parede
        self.last_gimbal[u] = stamp_ns
        angle = msg.position[msg.name.index('tilt_joint')]
        t = tf(f'{u}/base_link', f'{u}/gimbal_link', GIMBAL, tilt_quat(angle))
        t.header.stamp = self._stamp(msg.header.stamp)
        self.br.sendTransform(t)


def main(args=None) -> int:
    # Ctrl+C no terminal manda SIGINT ao grupo todo: o nó recebe um do terminal e
    # outro do launch. O sinal só pede a parada (padrão do cap. 8).
    with rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO):
        try:
            node = FrameBroadcaster()
        except ValueError as err:
            print(f'[FATAL] {err}', file=sys.stderr)
            return 1
        stop = []
        for sig in (signal.SIGINT, signal.SIGTERM):
            signal.signal(sig, lambda signum, frame: stop.append(signum))
        while rclpy.ok() and not stop:
            rclpy.spin_once(node, timeout_sec=0.1)
        node.destroy_node()
    return 0


if __name__ == '__main__':
    sys.exit(main())
