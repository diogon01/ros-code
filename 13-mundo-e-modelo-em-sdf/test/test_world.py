"""Cap. 13: o template vira um SDF válido, e o mundo carrega e renderiza."""
import os
import shutil
import signal
import subprocess
import time
import xml.etree.ElementTree as ET

import pytest

from c13_world.world import build_world, parse_cam

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
WORLDS = os.path.join(HERE, 'worlds')
MODELS = os.path.join(HERE, 'models')


def test_template_has_no_markers_left():
    sdf = build_world(WORLDS, 'full', '5472x3648', 4)
    assert '@' not in sdf
    root = ET.fromstring(sdf)
    names = [m.get('name') for m in root.iter('model')]
    assert names == ['ground_plane', 'sea', 'uav1', 'uav2', 'uav3', 'uav4']
    assert root.find('.//include/uri').text == 'model://oil_rig_benkos'
    widths = {w.text for w in root.iter('width')}
    assert widths == {'5472'}


def test_bad_arguments_are_refused():
    with pytest.raises(ValueError):
        build_world(WORLDS, 'enorme')
    with pytest.raises(ValueError):
        build_world(WORLDS, uavs=5)
    assert '<model name="uav1">' not in build_world(WORLDS, uavs=0)
    with pytest.raises(ValueError):
        parse_cam('0x480')


def test_mesh_sizes_match_description():
    def faces(name):
        with open(os.path.join(MODELS, 'oil_rig_benkos', 'meshes', name)) as f:
            return sum(1 for line in f if line.startswith('f '))
    assert faces('oil_rig_benkos_light.obj') == 18000
    assert faces('oil_rig_benkos.obj') == 58340


def _gz(*args, timeout=10):
    env = dict(os.environ, GZ_PARTITION='teste_c13')   # não ver o Gazebo de outro teste
    return subprocess.run(['gz', *args], capture_output=True, text=True, timeout=timeout, env=env)


@pytest.mark.skipif(shutil.which('nvidia-smi') is None, reason='sem GPU NVIDIA para renderizar')
def test_world_loads_and_camera_publishes(tmp_path):
    path = tmp_path / 'inspecao.sdf'
    path.write_text(build_world(WORLDS, 'light', '640x427', 1))
    env = dict(os.environ, GZ_SIM_RESOURCE_PATH=MODELS, GZ_PARTITION='teste_c13',
               __NV_PRIME_RENDER_OFFLOAD='1', __GLX_VENDOR_LIBRARY_NAME='nvidia',
               __EGL_VENDOR_LIBRARY_FILENAMES='/usr/share/glvnd/egl_vendor.d/10_nvidia.json')
    proc = subprocess.Popen(['gz', 'sim', '-s', '-r', '--headless-rendering', str(path)],
                            env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    try:
        deadline = time.monotonic() + 60
        while time.monotonic() < deadline:
            if '/uav1/camera/image_raw' in _gz('topic', '-l').stdout:
                break
            time.sleep(0.5)
        # `gz topic -f` não para sozinho: medimos 12 s e cortamos.
        try:
            rate = _gz('topic', '-f', '-t', '/uav1/camera/image_raw', timeout=12).stdout
        except subprocess.TimeoutExpired as e:
            rate = e.stdout.decode() if isinstance(e.stdout, bytes) else (e.stdout or '')
        hz = [float(x.split(':')[1]) for x in rate.splitlines() if 'average rate' in x]
        assert hz and 1.5 < hz[-1] < 2.5, rate          # câmera a 2 Hz
    finally:
        proc.send_signal(signal.SIGINT)
        out, _ = proc.communicate(timeout=30)
    assert 'Unable to find uri' not in out, out


def test_missing_resource_path_fails_with_exit_zero(tmp_path):
    """Sem GZ_SIM_RESOURCE_PATH, o gz sai na hora, com erro no log e código 0."""
    path = tmp_path / 'inspecao.sdf'
    path.write_text(build_world(WORLDS, 'light', '640x427', 1))
    env = {k: v for k, v in os.environ.items() if k != 'GZ_SIM_RESOURCE_PATH'}
    p = subprocess.run(['gz', 'sim', '-s', '-r', str(path)], env=env,
                       capture_output=True, text=True, timeout=60)
    assert 'Unable to find uri[model://oil_rig_benkos_light]' in p.stdout + p.stderr
    assert p.returncode == 0
