"""Pose da câmera no instante de cada imagem (cap. 15; o cap. 16 usa a mesma ideia).

    ros2 run c15_frames frame_probe --ros-args -p use_sim_time:=true [-p uav:=uav1] [-p n:=6]

Para cada `camera_info` (2 Hz), guarda o carimbo e o frame da imagem e pede ao
tf2 a pose desse frame em `map` NAQUELE instante. Não bloqueia o callback
esperando o tf: um timer de relógio de parede (não para quando a simulação
pausa) tenta de novo, cada carimbo tem 1 s para ser resolvido e a sonda toda
tem `total_s`. Sai com 0 se resolveu todos.
"""
import math
import sys
import time

import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo
from tf2_ros import Buffer, TransformException, TransformListener


class FrameProbe(Node):
    def __init__(self):
        super().__init__('frame_probe')
        self.uav = self.declare_parameter('uav', 'uav1').value
        self.n = self.declare_parameter('n', 6).value
        self.target = self.declare_parameter('target', 'map').value
        total_s = self.declare_parameter('total_s', 30.0).value
        if self.n <= 0:
            raise ValueError('n precisa ser positivo')
        if not (isinstance(total_s, (int, float)) and math.isfinite(total_s) and total_s > 0):
            raise ValueError(f'total_s precisa ser finito e positivo: {total_s!r}')
        self.deadline = time.monotonic() + total_s
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.ok, self.fail, self.pending = 0, 0, []
        self.create_subscription(CameraInfo, f'/{self.uav}/camera/camera_info', self._on_info, 1)
        self.create_timer(0.05, self._resolve, clock=Clock(clock_type=ClockType.STEADY_TIME))

    @property
    def done(self) -> bool:
        return self.ok + self.fail >= self.n or time.monotonic() > self.deadline

    def _on_info(self, msg: CameraInfo):
        stamp = Time.from_msg(msg.header.stamp)
        if stamp.nanoseconds == 0:
            return                                 # relógio ainda não andou: sem instante
        if self.ok + self.fail + len(self.pending) < self.n:
            self.pending.append((stamp, msg.header.frame_id, time.monotonic() + 1.0))

    def _resolve(self):
        for item in list(self.pending):
            stamp, frame, deadline = item
            label = f'imagem t={stamp.nanoseconds / 1e9:.3f} s'
            try:
                t = self.buffer.lookup_transform(self.target, frame, stamp)
            except TransformException as err:
                if time.monotonic() < deadline:
                    continue                       # o tf daquele instante pode chegar
                self.fail += 1
                self.get_logger().error(f'{label}: {err}')
            else:
                self.ok += 1
                p = t.transform.translation
                self.get_logger().info(f'{label}: {frame} em {self.target} '
                                       f'({p.x:.2f}, {p.y:.2f}, {p.z:.2f})')
            self.pending.remove(item)


def main(args=None) -> int:
    with rclpy.init(args=args):
        try:
            node = FrameProbe()
        except ValueError as err:
            print(f'[FATAL] {err}', file=sys.stderr)
            return 1
        try:
            while rclpy.ok() and not node.done:
                rclpy.spin_once(node, timeout_sec=0.1)
        except KeyboardInterrupt:
            return 130
        if node.ok + node.fail < node.n:
            node.get_logger().error(f'prazo total vencido: {node.ok + node.fail} de {node.n} '
                                    f'imagens chegaram em /{node.uav}/camera/camera_info')
        node.get_logger().info(f'{node.ok}/{node.n} poses resolvidas')
        return 0 if node.ok == node.n else 1


if __name__ == '__main__':
    sys.exit(main())
