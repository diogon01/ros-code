"""Cap. 16: captura confirmada, com e sem simulador."""
import os
import re
import shutil
import signal
import subprocess
import threading
import time

import pytest
import rclpy
from rclpy.parameter import Parameter
from sensor_msgs.msg import CameraInfo, Image

from c16_capture.capture import CaptureNode, image_id, intrinsics


def test_intrinsics_from_k():
    info = CameraInfo()
    info.k = [853.3, 0.0, 640.0, 0.0, 853.4, 426.5, 0.0, 0.0, 1.0]
    assert intrinsics(info) == pytest.approx((853.3, 853.4, 640.0, 426.5))


def test_image_id_is_sortable():
    assert image_id('uav2', 'c16', 7) == 'uav2_c16_00007'
    assert image_id('uav2', 'c16', 7) < image_id('uav2', 'c16', 12)


def _frame(sec, frame='uav9/camera_optical', size=(1280, 853)):
    img, info = Image(), CameraInfo()
    for m in (img, info):
        m.header.stamp.sec, m.header.frame_id = sec, frame
        m.width, m.height = size
    return img, info


def test_wait_pairs_only_matching_info_and_honours_close(tmp_path):
    rclpy.init()
    try:
        node = CaptureNode(namespace='teste_c16w', parameter_overrides=[
            Parameter('uav', value='uav9'), Parameter('out_dir', value=str(tmp_path)),
            Parameter('timeout_s', value=0.3)])
        img, _ = _frame(5)
        node.last_img = img
        node.infos.append(_frame(5, frame='outro_frame')[1])        # frame divergente
        node.infos.append(_frame(5, size=(640, 480))[1])            # resolução divergente
        node.infos.append(_frame(4)[1])                             # outro instante
        assert node._wait_frame(0) == (None, 'imagem sem camera_info do mesmo instante, frame e tamanho')
        good = _frame(5)[1]
        node.infos.append(good)
        assert node._wait_frame(0) == (img, good)
        assert node._wait_frame(5 * 10**9) == (None, 'sem imagem nova em 0.3 s')
        node.close()                                                # encerramento vence o par
        assert node._wait_frame(0) == (None, 'nó encerrando')
        node.destroy_node()
    finally:
        rclpy.shutdown()


def _node(env, *params):
    args = ['ros2', 'run', 'c16_capture', 'capture', '--ros-args']
    for p in params:
        args += ['-p', p]
    return subprocess.Popen(args, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
                            env=env)


def _call(env, service, timeout=30):
    p = subprocess.run(['ros2', 'service', 'call', service, 'std_srvs/srv/Trigger'],
                       capture_output=True, text=True, timeout=timeout, env=env)
    return p.stdout + p.stderr


def _stop(node):
    node.send_signal(signal.SIGINT)
    out, _ = node.communicate(timeout=20)
    return out


def test_bad_timeout_is_fatal(tmp_path):
    p = subprocess.run(['ros2', 'run', 'c16_capture', 'capture', '--ros-args',
                        '-r', '__ns:=/teste_c16t', '-p', f'out_dir:={tmp_path}',
                        '-p', 'timeout_s:=0.0'], capture_output=True, text=True, timeout=30)
    assert p.returncode == 1 and 'timeout_s precisa ser positivo e finito' in p.stderr


def test_no_image_means_failure_and_one_capture_at_a_time(tmp_path):
    """Sem câmera, o serviço responde false; um segundo pedido simultâneo é recusado."""
    env = dict(os.environ, ROS_DOMAIN_ID='44')
    node = _node(env, 'uav:=uav9', f'out_dir:={tmp_path}', 'timeout_s:=3.0')
    try:
        time.sleep(3)
        outs = []
        first = threading.Thread(target=lambda: outs.append(_call(env, '/uav9/capture')))
        first.start()
        time.sleep(1.0)                                # o primeiro está esperando a imagem
        second = _call(env, '/uav9/capture')
        first.join(timeout=30)
        assert 'success=False' in second and 'captura em andamento' in second, second
        assert 'success=False' in outs[0] and 'nenhuma imagem em 3.0 s' in outs[0], outs
        runs = list(tmp_path.iterdir())
        assert len(runs) == 1 and list(runs[0].iterdir()) == []   # nada gravado
    finally:
        out = _stop(node)
    assert node.returncode == 0, out


@pytest.mark.skipif(shutil.which('nvidia-smi') is None, reason='sem GPU NVIDIA para renderizar')
def test_capture_event_matches_file_pose_and_stamp(tmp_path):
    env = dict(os.environ, GZ_PARTITION='teste_c16', ROS_DOMAIN_ID='45')
    launch = subprocess.Popen(['ros2', 'launch', 'c16_capture', 'captura.launch.py', 'uavs:=1',
                               f'out_dir:={tmp_path}'],
                              stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
                              start_new_session=True, env=env)
    try:
        time.sleep(16)
        echo = subprocess.Popen(['ros2', 'topic', 'echo', '--once', '--no-daemon',
                                 '/uav1/capture_event'], stdout=subprocess.PIPE,
                                stderr=subprocess.STDOUT, text=True, env=env)
        frames = subprocess.Popen(['ros2', 'topic', 'echo', '--no-daemon', '/uav1/camera/image_raw',
                                   '--field', 'header.stamp'], stdout=subprocess.PIPE,
                                  stderr=subprocess.STDOUT, text=True, env=env)
        time.sleep(3)
        out = _call(env, '/uav1/capture')
        event, _ = echo.communicate(timeout=30)
        time.sleep(1.0)
        frames.send_signal(signal.SIGINT)
        seen, _ = frames.communicate(timeout=20)
        assert 'success=True' in out, out
        assert 'câmera em map (-67.70, 0.00, 59.90)' in out, out
        jpgs = list(tmp_path.glob('uav1/*/uav1_c16_00001.jpg'))
        assert len(jpgs) == 1 and jpgs[0].read_bytes()[:2] == b'\xff\xd8'   # JPEG
        assert f'image_path: {jpgs[0]}' in event, event
        assert 'frame_id: map' in event and 'image_id: uav1_c16_00001' in event
        assert 'x: -67.7' in event and 'z: 59.9' in event
        assert 'waypoint_id: -1' in event and 'width: 1280' in event
        # A orientação é a do frame óptico: z da câmera olhando para +x do mundo.
        assert 'w: 0.5' in event or 'w: -0.5' in event, event
        sec = [ln for ln in event.splitlines() if ln.strip().startswith('sec:')]
        nsec = [ln for ln in event.splitlines() if ln.strip().startswith('nanosec:')]
        assert sec and int(sec[0].split(':')[1]) > 0      # carimbo da imagem, não zero
        # O carimbo do evento é o de um quadro que a câmera publicou de fato.
        stamp = (int(sec[0].split(':')[1]), int(nsec[0].split(':')[1]))
        pairs = re.findall(r'sec: (\d+)\s+nanosec: (\d+)', seen)
        published = sorted(int(s) * 10**9 + int(n) for s, n in pairs)
        event_ns = stamp[0] * 10**9 + stamp[1]
        # E é o PRIMEIRO quadro depois do pedido: o instante do pedido sai da resposta.
        offset = float(re.search(r'imagem ([+-][0-9.]+) s em relação ao pedido', out).group(1))
        t_req = event_ns - round(offset * 1e9)
        assert offset > 0 and event_ns in published, (stamp, published)
        # O deslocamento vem arredondado ao milissegundo: nenhum quadro publicado
        # claramente depois do pedido (> 1 ms) pode ser anterior ao do evento.
        assert not [s for s in published if t_req + 10**6 < s < event_ns], (t_req, published)
    finally:
        os.killpg(launch.pid, signal.SIGINT)
        launch.communicate(timeout=40)
