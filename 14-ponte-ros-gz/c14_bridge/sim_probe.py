"""Sonda de relógio (cap. 14): espera o /clock e compara tempo simulado e de parede.

    ros2 run c14_bridge sim_probe --ros-args -p use_sim_time:=true [-p wait:=false]

Com `wait:=true` (padrão), não começa antes do primeiro /clock (prazo de 10 s;
sem ele, sai com 1). Depois conta 5 ticks de 1 s *simulado* e diz quanto tempo
de parede passou. Com `wait:=false`, mostra o que o nó vê antes do relógio.
"""
import sys
import time

import rclpy
from rclpy.node import Node

TICKS = 5


def wait_for_clock(node: Node, timeout_s: float) -> bool:
    """Gira o nó até o relógio dele sair do zero, ou o prazo (de parede) vencer."""
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        if node.get_clock().now().nanoseconds > 0:
            return True
        rclpy.spin_once(node, timeout_sec=0.1)
    return False


def main(args=None) -> int:
    with rclpy.init(args=args):
        node = rclpy.create_node('sim_probe')
        wait = node.declare_parameter('wait', True).value
        log = node.get_logger()
        sim = node.get_parameter('use_sim_time').value
        log.info(f'use_sim_time={sim}; agora, antes de girar: '
                 f'{node.get_clock().now().nanoseconds / 1e9:.3f} s')
        if wait and not wait_for_clock(node, 10.0):
            log.error('nenhum /clock em 10 s: a ponte está no ar?')
            return 1
        ticks, start_wall = [], time.monotonic()
        node.create_timer(1.0, lambda: ticks.append(node.get_clock().now().nanoseconds))
        while len(ticks) < TICKS and time.monotonic() - start_wall < 30.0:
            rclpy.spin_once(node, timeout_sec=0.1)
        wall = time.monotonic() - start_wall
        if len(ticks) < TICKS:
            log.error(f'só {len(ticks)} ticks em {wall:.1f} s de parede')
            return 1
        log.info(f'{TICKS} ticks de 1 s no relógio do nó em {wall:.1f} s de parede; '
                 f'primeiro em t={ticks[0] / 1e9:.3f} s')
    return 0


if __name__ == '__main__':
    sys.exit(main())
