"""Cliente do GotoWaypoint (cap. 7): pede um ponto e trata os três silêncios.

Uso: ros2 run c07_services goto_client X Y Z [--ros-args -r __ns:=/uav1]
Saída: 0 chegou, 1 servidor indisponível, 2 sem resposta no prazo, 3 recusado.
"""
import sys

import rclpy
from rclpy.node import Node
from uav_interfaces.srv import GotoWaypoint

OK, UNAVAILABLE, TIMEOUT, REFUSED = 0, 1, 2, 3


def call_goto(node: Node, x: float, y: float, z: float,
              wait_s: float = 5.0, timeout_s: float = 5.0):
    """Chama o serviço `goto` do nó; devolve (código, resposta ou None)."""
    cli = node.create_client(GotoWaypoint, 'goto')
    try:
        if not cli.wait_for_service(timeout_sec=wait_s):
            return UNAVAILABLE, None
        future = cli.call_async(GotoWaypoint.Request(x=x, y=y, z=z))
        rclpy.spin_until_future_complete(node, future, timeout_sec=timeout_s)
        if not future.done():
            cli.remove_pending_request(future)
            return TIMEOUT, None
        resp = future.result()
        return (OK if resp.reached else REFUSED), resp
    finally:
        node.destroy_client(cli)


def main(args=None) -> int:
    argv = rclpy.utilities.remove_ros_args(args=sys.argv)
    x, y, z = (float(v) for v in argv[1:4])
    with rclpy.init(args=args):
        node = rclpy.create_node('goto_client')
        code, resp = call_goto(node, x, y, z)
        log = node.get_logger()
        if code == OK:
            log.info(f'chegou: err_m={resp.err_m:.2f}')
        elif code == UNAVAILABLE:
            log.error('serviço goto indisponível')
        elif code == TIMEOUT:
            log.error('serviço goto não respondeu no prazo')
        else:
            log.warning('servidor recusou o ponto')
    return code


if __name__ == '__main__':
    sys.exit(main())
