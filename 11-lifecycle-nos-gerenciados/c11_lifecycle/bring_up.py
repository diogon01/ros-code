"""Leva o nó gerenciado até `active` (cap. 11): configure, depois activate.

    ros2 run c11_lifecycle bring_up --ros-args -r __ns:=/uav1

Sai com 0 (confirmado em `active`), 1 (serviço de lifecycle indisponível),
2 (transição recusada) ou 3 (sem resposta no prazo: a transição pode ainda
acontecer depois), dizendo em que estado o nó ficou. É o que um launch ou um
gerenciador faz pelo usuário.
"""
import sys

from lifecycle_msgs.msg import Transition
from lifecycle_msgs.srv import ChangeState, GetState
import rclpy
from rclpy.node import Node

OK, UNAVAILABLE, REFUSED, TIMEOUT = 0, 1, 2, 3


def _call(node: Node, client, request, timeout_s: float):
    """Devolve a resposta, ou None se o prazo venceu (o pedido é abandonado)."""
    future = client.call_async(request)
    rclpy.spin_until_future_complete(node, future, timeout_sec=timeout_s)
    if not future.done():
        client.remove_pending_request(future)
        return None
    return future.result()


def _label(node: Node, get, wait_s: float) -> str:
    state = _call(node, get, GetState.Request(), wait_s)
    return state.current_state.label if state else '?'


def bring_up(node: Node, target: str = 'uav_state', wait_s: float = 5.0):
    """Devolve (código, rótulo do estado final)."""
    change = node.create_client(ChangeState, f'{target}/change_state')
    get = node.create_client(GetState, f'{target}/get_state')
    if not (change.wait_for_service(timeout_sec=wait_s) and get.wait_for_service(timeout_sec=wait_s)):
        return UNAVAILABLE, '?'
    for tid in (Transition.TRANSITION_CONFIGURE, Transition.TRANSITION_ACTIVATE):
        res = _call(node, change, ChangeState.Request(transition=Transition(id=tid)), wait_s)
        if res is None:
            return TIMEOUT, _label(node, get, wait_s)
        if not res.success:
            return REFUSED, _label(node, get, wait_s)
    label = _label(node, get, wait_s)
    return (OK if label == 'active' else TIMEOUT), label   # sucesso só confirmado


def main(args=None) -> int:
    with rclpy.init(args=args):
        node = rclpy.create_node('bring_up')
        code, label = bring_up(node)
        log = node.get_logger()
        if code == OK:
            log.info(f'uav_state: {label}')
        elif code == UNAVAILABLE:
            log.error('serviços de lifecycle do uav_state indisponíveis')
        elif code == REFUSED:
            log.error(f'transição recusada; uav_state ficou em {label}')
        else:
            log.error(f'sem confirmação no prazo; uav_state em {label}')
    return code


if __name__ == '__main__':
    sys.exit(main())
