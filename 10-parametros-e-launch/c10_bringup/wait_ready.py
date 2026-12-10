"""Confirmação de prontidão (cap. 10): espera o serviço e a action do UAV.

Sai com 0 quando `goto` e `execute_sector_scan` aparecem no grafo (há um
servidor descoberto para cada um) dentro do prazo, e com 1 caso contrário,
dizendo o que faltou. Não faz nenhuma chamada: confirma descoberta, não que o
servidor vá responder. O launch usa o código de saída para
decidir se sobe a missão. Mesma ideia do warmup MAVLink do porte
(exp7_mavlink_warmup.py): só seguir quando a outra ponta está pronta de fato.
"""
import math
import sys
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from uav_interfaces.action import ExecuteSectorScan
from uav_interfaces.srv import GotoWaypoint


def wait_ready(node: Node, timeout_s: float) -> list:
    """Devolve a lista do que NÃO ficou pronto no prazo (vazia = tudo pronto)."""
    deadline = time.monotonic() + timeout_s
    checks = {
        'serviço goto': node.create_client(GotoWaypoint, 'goto').wait_for_service,
        'action execute_sector_scan':
            ActionClient(node, ExecuteSectorScan, 'execute_sector_scan').wait_for_server,
    }
    missing = []
    for name, wait in checks.items():
        left = max(0.0, deadline - time.monotonic())
        if not wait(timeout_sec=left):
            missing.append(name)
    return missing


def main(args=None) -> int:
    with rclpy.init(args=args):
        node = rclpy.create_node('wait_ready')
        timeout_s = float(node.declare_parameter('timeout_s', 15.0).value)
        log = node.get_logger()
        if not (math.isfinite(timeout_s) and timeout_s > 0.0):
            log.error(f'timeout_s precisa ser finito e positivo (veio {timeout_s})')
            return 1
        t0 = time.monotonic()
        missing = wait_ready(node, timeout_s)
        if missing:
            log.error(f'não ficou pronto em {timeout_s:.0f} s: {", ".join(missing)}')
            return 1
        log.info(f'UAV pronto em {time.monotonic() - t0:.1f} s')
    return 0


if __name__ == '__main__':
    sys.exit(main())
