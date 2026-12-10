"""Cliente da action ExecuteSectorScan (cap. 9): manda a meta, acompanha, cancela.

Uso: ros2 run c09_actions scan_client ROWS COLS [CANCELAR_APOS_S]
     [--ros-args -r __ns:=/uav1]
Saída: 0 concluída, 1 servidor indisponível, 2 recusada, 3 abortada, 4 cancelada,
       5 sem resultado no prazo.
"""
import sys

import rclpy
from action_msgs.msg import GoalStatus
from rclpy.action import ActionClient
from rclpy.node import Node
from uav_interfaces.action import ExecuteSectorScan

OK, UNAVAILABLE, REJECTED, ABORTED, CANCELED, NO_RESULT = 0, 1, 2, 3, 4, 5
CODES = {GoalStatus.STATUS_SUCCEEDED: OK, GoalStatus.STATUS_ABORTED: ABORTED,
         GoalStatus.STATUS_CANCELED: CANCELED}   # qualquer outro estado: desconhecido (5)


def run_scan(node: Node, goal, cancel_after_s: float = 0.0,
             on_feedback=None, wait_s: float = 5.0, result_s: float = 120.0,
             executor=None):
    """Manda a meta e espera o fim. Devolve (código, resultado ou None).

    `executor`: None usa o executor global do rclpy; passe um próprio para
    rodar duas missões em threads diferentes.
    """
    client = ActionClient(node, ExecuteSectorScan, 'execute_sector_scan')
    try:
        return _run(node, client, goal, cancel_after_s, on_feedback, wait_s, result_s, executor)
    finally:
        client.destroy()                # o cliente de action é do chamador, não do nó


def _run(node, client, goal, cancel_after_s, on_feedback, wait_s, result_s, executor):
    if not client.wait_for_server(timeout_sec=wait_s):
        return UNAVAILABLE, None
    feedback = on_feedback or (lambda fb: None)
    sent = client.send_goal_async(goal, feedback_callback=lambda m: feedback(m.feedback))
    rclpy.spin_until_future_complete(node, sent, executor=executor, timeout_sec=wait_s)
    handle = sent.result()
    if handle is None:
        return NO_RESULT, None          # o servidor sumiu antes de aceitar ou recusar
    if not handle.accepted:
        return REJECTED, None
    result_future = handle.get_result_async()
    if cancel_after_s > 0:
        rclpy.spin_until_future_complete(node, result_future, executor=executor, timeout_sec=cancel_after_s)
        if not result_future.done():
            _cancel(node, handle, wait_s, executor)
    rclpy.spin_until_future_complete(node, result_future, executor=executor, timeout_sec=result_s)
    if not result_future.done():
        _cancel(node, handle, wait_s, executor)   # tenta não deixar a varredura órfã
        return NO_RESULT, None
    res = result_future.result()
    return CODES.get(res.status, NO_RESULT), res.result


def _cancel(node: Node, handle, wait_s: float, executor=None) -> bool:
    """Pede o cancelamento e espera a confirmação, com prazo."""
    future = handle.cancel_goal_async()
    rclpy.spin_until_future_complete(node, future, executor=executor, timeout_sec=wait_s)
    accepted = future.done() and len(future.result().goals_canceling) > 0
    if not accepted:
        node.get_logger().warning('cancelamento não confirmado pelo servidor')
    return accepted


def main(args=None) -> int:
    argv = rclpy.utilities.remove_ros_args(args=sys.argv)
    rows, cols = int(argv[1]), int(argv[2])
    cancel_after = float(argv[3]) if len(argv) > 3 else 0.0
    goal = ExecuteSectorScan.Goal(sector_id='S1', grid_rows=rows, grid_cols=cols,
                                  standoff_m=6.0, z_min=5.0, z_max=25.0)
    with rclpy.init(args=args):
        node = rclpy.create_node('scan_client')
        log = node.get_logger()

        def show(fb):
            log.info(f'ponto {fb.current_waypoint}/{fb.total_waypoints} '
                     f'({fb.percent:.0f}%), fotos: {fb.captures}')

        code, result = run_scan(node, goal, cancel_after, show)
        if code == UNAVAILABLE:
            log.error('servidor de varredura indisponível')
        elif code == REJECTED:
            log.error('meta recusada pelo servidor')
        elif code == NO_RESULT:
            log.error('sem resultado no prazo, ou desfecho desconhecido')
        else:
            label = {OK: 'concluída', ABORTED: 'abortada', CANCELED: 'cancelada'}[code]
            log.info(f'{label}: fotos={result.captures_ok}, detalhe="{result.detail}"')
    return code


if __name__ == '__main__':
    sys.exit(main())
