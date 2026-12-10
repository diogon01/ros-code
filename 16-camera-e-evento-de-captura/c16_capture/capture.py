"""Captura confirmada (cap. 16): o serviço só responde sucesso depois que a foto
existe no disco, com a pose da câmera no instante da imagem.

    ros2 run c16_capture capture --ros-args -p use_sim_time:=true -p uav:=uav1 \
        [-p out_dir:=~/capturas_c16] [-p fresh:=true] [-p timeout_s:=3.0]
    ros2 service call /uav1/capture std_srvs/srv/Trigger

Porte do exp7_capture_node.py do TCC, com três mudanças:
- `fresh:=true` espera uma imagem com carimbo POSTERIOR ao pedido; o original
  usava a última imagem recebida, de qualquer idade (`fresh:=false` reproduz);
- a pose vem do tf2 no carimbo da imagem, no frame óptico que a própria imagem
  declara (cap. 15), não da última odometria;
- o pedido é um serviço com resposta, não um tópico: sem imagem, sem tf ou sem
  arquivo, quem pediu recebe `success: false` e o motivo.

Uma captura por vez: um segundo pedido durante a primeira é recusado na hora.
Cada execução do nó grava num diretório próprio, e nada é sobrescrito.
"""
import collections
import math
import os
import signal
import sys
import threading
import time

import cv2
from cv_bridge import CvBridge, CvBridgeError
import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener
from uav_interfaces.msg import CaptureEvent


def intrinsics(info: CameraInfo) -> tuple:
    """(fx, fy, cx, cy) da matriz K, linha a linha."""
    k = info.k
    return float(k[0]), float(k[4]), float(k[2]), float(k[5])


def image_id(uav: str, mission: str, n: int) -> str:
    return f'{uav}_{mission}_{n:05d}'


def stamp_ns(msg) -> int:
    return Time.from_msg(msg.header.stamp).nanoseconds


class CaptureNode(Node):
    def __init__(self, **kwargs):
        super().__init__('capture', **kwargs)
        self.uav = self.declare_parameter('uav', 'uav1').value
        root = os.path.expanduser(self.declare_parameter('out_dir', '~/capturas_c16').value)
        self.fresh = self.declare_parameter('fresh', True).value
        self.timeout_s = self.declare_parameter('timeout_s', 3.0).value
        self.mission = self.declare_parameter('mission_id', 'c16').value
        self.quality = self.declare_parameter('jpeg_quality', 92).value
        if not (math.isfinite(self.timeout_s) and self.timeout_s > 0.0):
            raise ValueError('timeout_s precisa ser positivo e finito')

        # Diretório próprio por execução: reiniciar o nó não sobrescreve fotos.
        run = time.strftime('%Y%m%d-%H%M%S')
        self.out_dir = os.path.join(root, f'{run}-{os.getpid()}')
        os.makedirs(self.out_dir, exist_ok=False)

        self.bridge = CvBridge()
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.cond = threading.Condition()       # protege tudo o que está abaixo
        self.last_img, self.infos = None, collections.deque(maxlen=8)
        self.count, self.busy, self.closing = 0, False, False

        sensors = MutuallyExclusiveCallbackGroup()   # imagem e calibração andam sempre
        self.create_subscription(Image, f'/{self.uav}/camera/image_raw', self._on_image,
                                 QoSProfile(depth=1), callback_group=sensors)
        self.create_subscription(CameraInfo, f'/{self.uav}/camera/camera_info', self._on_info,
                                 QoSProfile(depth=4), callback_group=sensors)
        self.pub = self.create_publisher(CaptureEvent, f'/{self.uav}/capture_event', 10)
        self.create_service(Trigger, f'/{self.uav}/capture', self._on_capture,
                            callback_group=ReentrantCallbackGroup())
        self.get_logger().info(f'{self.uav}: pronto, fotos em {self.out_dir}, fresh={self.fresh}')

    # ---------- sensores ----------
    def _on_image(self, msg: Image):
        with self.cond:
            self.last_img = msg
            self.cond.notify_all()

    def _on_info(self, msg: CameraInfo):
        with self.cond:
            self.infos.append(msg)
            self.cond.notify_all()

    def _info_for(self, img):
        """A calibração do MESMO instante, frame e tamanho da imagem.

        O Gazebo publica as duas juntas; uma calibração de outro frame ou de
        outra resolução tornaria os intrínsecos do evento falsos.
        """
        return next((i for i in self.infos
                     if stamp_ns(i) == stamp_ns(img) and i.header.frame_id == img.header.frame_id
                     and (i.width, i.height) == (img.width, img.height)), None)

    def close(self):
        """Acorda quem espera: o encerramento não deixa pedido pendurado."""
        with self.cond:
            self.closing = True
            self.cond.notify_all()

    # ---------- espera ----------
    def _wait_frame(self, t_req: int):
        """(imagem, calibração) com carimbo > t_req, ou (None, motivo)."""
        deadline = time.monotonic() + self.timeout_s      # prazo de parede, finito
        with self.cond:
            while True:
                if self.closing:                            # encerramento e prazo primeiro
                    return None, 'nó encerrando'
                left = deadline - time.monotonic()
                img = self.last_img
                if left > 0 and img is not None and (not self.fresh or stamp_ns(img) > t_req):
                    info = self._info_for(img)
                    if info is not None:
                        return img, info
                if left <= 0:
                    if img is None:
                        return None, f'nenhuma imagem em {self.timeout_s:.1f} s'
                    if self.fresh and stamp_ns(img) <= t_req:
                        return None, f'sem imagem nova em {self.timeout_s:.1f} s'
                    return None, 'imagem sem camera_info do mesmo instante, frame e tamanho'
                self.cond.wait(left)

    def _camera_pose(self, frame: str, stamp: Time):
        deadline = time.monotonic() + 1.0
        while True:
            try:
                return self.buffer.lookup_transform('map', frame, stamp)
            except TransformException:
                if time.monotonic() > deadline or self.closing:
                    raise
                time.sleep(0.02)

    # ---------- serviço ----------
    def _fail(self, resp, why: str):
        self.get_logger().error(f'{self.uav}: captura falhou: {why}')
        resp.success, resp.message = False, why
        return resp

    def _on_capture(self, req, resp):
        with self.cond:
            if self.busy:
                return self._fail(resp, 'captura em andamento')
            self.busy = True
            self.count += 1
            n = self.count                         # o número é reservado aqui, uma vez
        try:
            return self._capture(n, resp)
        finally:
            with self.cond:
                self.busy = False

    def _capture(self, n: int, resp):
        t_req = self.get_clock().now().nanoseconds
        if t_req == 0:
            return self._fail(resp, 'relógio em zero: o /clock está chegando?')
        img, info = self._wait_frame(t_req)
        if img is None:
            return self._fail(resp, info)
        stamp = Time.from_msg(img.header.stamp)
        frame = img.header.frame_id                # uavN/camera_optical (SDF, cap. 15)
        try:
            tf = self._camera_pose(frame, stamp)
        except TransformException as err:
            return self._fail(resp, f'sem pose de {frame} no instante da imagem: {err}')

        iid = image_id(self.uav, self.mission, n)
        path = os.path.join(self.out_dir, iid + '.jpg')
        if os.path.exists(path):
            return self._fail(resp, f'{path} já existe; nada foi sobrescrito')
        try:
            pixels = self.bridge.imgmsg_to_cv2(img, 'bgr8')     # a imagem vem em rgb8
            written = cv2.imwrite(path, pixels, [cv2.IMWRITE_JPEG_QUALITY, self.quality])
            size = os.path.getsize(path) if written and os.path.isfile(path) else 0
        except (CvBridgeError, cv2.error, OSError, ValueError) as err:
            return self._fail(resp, f'não gravou {path}: {err}')
        if size == 0:
            return self._fail(resp, f'não gravou {path}')

        ev = CaptureEvent()
        ev.header.stamp, ev.header.frame_id = img.header.stamp, 'map'
        ev.mission_id, ev.uav_id, ev.image_id = self.mission, self.uav, iid
        ev.waypoint_id = -1                        # o nó não sabe o ponto; a missão sabe
        tr, q = tf.transform.translation, tf.transform.rotation
        ev.pose.position.x, ev.pose.position.y, ev.pose.position.z = tr.x, tr.y, tr.z
        ev.pose.orientation = q                    # orientação do frame óptico em map
        ev.fx, ev.fy, ev.cx, ev.cy = intrinsics(info)
        ev.width, ev.height = img.width, img.height
        ev.camera_model, ev.battery_pct, ev.image_path = 'PINHOLE', math.nan, path
        self.pub.publish(ev)

        lag = (stamp.nanoseconds - t_req) / 1e9
        msg = (f'{iid}: imagem {lag:+.3f} s em relação ao pedido, câmera em map '
               f'({tr.x:.2f}, {tr.y:.2f}, {tr.z:.2f}), {size} bytes')
        self.get_logger().info(msg)
        resp.success, resp.message = True, msg
        return resp


def main(args=None) -> int:
    with rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO):
        try:
            node = CaptureNode()
        except (ValueError, OSError) as err:
            print(f'[FATAL] {err}', file=sys.stderr)
            return 1
        stop = []
        for sig in (signal.SIGINT, signal.SIGTERM):
            signal.signal(sig, lambda signum, frame: stop.append(signum))   # só pede
        executor = MultiThreadedExecutor(num_threads=4)
        executor.add_node(node)
        try:
            while rclpy.ok() and not stop:
                executor.spin_once(timeout_sec=0.1)
        finally:
            node.close()                       # acorda uma captura que esteja esperando
            executor.remove_node(node)         # nenhum callback novo
            executor.spin_once(timeout_sec=0.1)
            executor.shutdown()                # espera capturas em andamento
            node.destroy_node()
    return 0


if __name__ == '__main__':
    sys.exit(main())
