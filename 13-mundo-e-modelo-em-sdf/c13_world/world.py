"""Gera o SDF do mundo de inspeção a partir dos templates (cap. 13).

Mesma técnica do exp7_stack.launch.py do porte: um template, várias instâncias,
com marcadores @...@ trocados por texto antes de o Gazebo ler o arquivo.
"""
import os

RIGS = {'light': 'oil_rig_benkos_light', 'full': 'oil_rig_benkos'}
# x y z roll pitch yaw: a 20 m de cada face, a 60 m de altura, olhando para ela.
POSES = ['-68 0 60 0 0 0', '68 0 60 0 0 3.1416', '0 -90 60 0 0 1.5708', '0 90 60 0 0 -1.5708']


def parse_cam(text: str) -> tuple:
    """'1280x853' -> (1280, 853)."""
    width, height = (int(v) for v in text.lower().split('x'))
    if width <= 0 or height <= 0:
        raise ValueError(f'resolução inválida: {text}')
    return width, height


def build_world(worlds_dir: str, rig: str = 'light', cam: str = '1280x853', uavs: int = 1) -> str:
    if rig not in RIGS:
        raise ValueError(f'rig precisa ser um de {sorted(RIGS)}')
    if not 0 <= uavs <= len(POSES):     # 0: mundo vazio, UAVs inseridos depois (cap. 14)
        raise ValueError(f'uavs precisa estar entre 0 e {len(POSES)}')
    width, height = parse_cam(cam)
    with open(os.path.join(worlds_dir, 'uav.sdf.in')) as f:
        uav = f.read()
    with open(os.path.join(worlds_dir, 'inspecao.sdf.in')) as f:
        world = f.read()
    blocks = ''.join(uav.replace('@UAV@', f'uav{i + 1}').replace('@POSE@', POSES[i])
                     .replace('@CAM_W@', str(width)).replace('@CAM_H@', str(height))
                     for i in range(uavs))
    return world.replace('@RIG@', RIGS[rig]).replace('@UAVS@', blocks)


def build_uav(worlds_dir: str, name: str, cam: str = '1280x853') -> str:
    """Um UAV sozinho, como documento SDF, para `ros_gz_sim create` (cap. 14)."""
    width, height = parse_cam(cam)
    with open(os.path.join(worlds_dir, 'uav.sdf.in')) as f:
        uav = f.read()
    model = (uav.replace('@UAV@', name).replace('@POSE@', '0 0 0 0 0 0')
             .replace('@CAM_W@', str(width)).replace('@CAM_H@', str(height)))
    return '<?xml version="1.0"?>\n<sdf version="1.9">\n' + model + '</sdf>\n'


def main() -> int:
    """`ros2 run c13_world make_world [light|full] [LARGURAxALTURA] [UAVS]`: imprime o SDF."""
    import sys
    from ament_index_python.packages import get_package_share_directory
    args = sys.argv[1:]
    rig = args[0] if len(args) > 0 else 'light'
    cam = args[1] if len(args) > 1 else '1280x853'
    uavs = int(args[2]) if len(args) > 2 else 1
    worlds = os.path.join(get_package_share_directory('c13_world'), 'worlds')
    print(build_world(worlds, rig, cam, uavs))
    return 0
