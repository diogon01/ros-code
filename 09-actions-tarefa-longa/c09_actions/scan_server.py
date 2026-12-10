"""Servidor da action ExecuteSectorScan (cap. 9).

Porte, para ROS 2, do SimpleActionServer de varredura do agente do TCC
(main: ros_iod/scripts/iod_uav_agent.py, on_scan). O voo é simulado: cada
ponto leva `step_s` segundos e gasta `battery_per_wp` da bateria.

Por que MultiThreadedExecutor (cap. 8): o rclpy agenda o execute como uma
tarefa do executor, fora de qualquer grupo de callback. Numa thread só, essa
tarefa ocupa a thread pelo tempo da varredura, e o pedido de cancelamento só
seria atendido depois que ela acabasse.
"""
import math
import signal
import sys
import threading
import time

from rcl_interfaces.msg import SetParametersResult
import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from uav_interfaces.action import ExecuteSectorScan

MIN_BATTERY = 0.20      # abaixo disto, a varredura aborta
MAX_POINTS = 400        # grade maior que isto é recusada antes de planejar


def plan_waypoints(rows: int, cols: int, standoff_m: float,
                   z_min: float, z_max: float) -> list:
    """Serpentina num plano vertical a `standoff_m` do alvo, de baixo para cima."""
    zs = [z_min + (z_max - z_min) * r / max(1, rows - 1) for r in range(rows)]
    wps = []
    for r, z in enumerate(zs):
        cs = range(cols) if r % 2 == 0 else reversed(range(cols))
        wps.extend((float(c), -standoff_m, z) for c in cs)
    return wps


def check_goal(goal) -> str:
    """Devolve '' se a meta é aceitável, ou o motivo da recusa."""
    if goal.grid_rows <= 0 or goal.grid_cols <= 0:
        return 'grade vazia'
    if goal.grid_rows * goal.grid_cols > MAX_POINTS:
        return f'grade com mais de {MAX_POINTS} pontos'
    if not all(math.isfinite(v) for v in (goal.standoff_m, goal.z_min, goal.z_max)):
        return 'distância ou altitude não é um número finito'
    if goal.standoff_m <= 0.0:
        return 'distância ao alvo precisa ser positiva'
    if goal.z_min >= goal.z_max:
        return 'z_min precisa ser menor que z_max'
    return ''


def check_params(step_s: float, drain: float) -> str:
    """Devolve '' se os parâmetros fazem sentido, ou o motivo."""
    if not (math.isfinite(step_s) and step_s > 0.0):
        return 'step_s precisa ser positivo'
    if not (math.isfinite(drain) and 0.0 <= drain <= 1.0):
        return 'battery_per_wp precisa estar entre 0 e 1'
    return ''


class ScanServer(Node):
    def __init__(self, **kwargs) -> None:
        super().__init__('scan_server', **kwargs)
        pair = (float(self.declare_parameter('step_s', 0.2).value),
                float(self.declare_parameter('battery_per_wp', 0.01).value))
        why = check_params(*pair)
        if why:
            raise ValueError(why)                # valor inválido no YAML: não sobe
        # O par vive numa tupla só: trocar a referência é atômico, e quem lê
        # nunca vê o step_s novo com o battery_per_wp antigo.
        self._pair = pair
        # Sem isto, `ros2 param set` "funciona" e o nó segue com o valor antigo (cap. 10).
        self.add_on_set_parameters_callback(self._on_params)        # valida
        self.add_post_set_parameters_callback(self._apply_params)   # aplica, já aceito
        self.stop = []                       # pedido de parada: o tratador de sinal anota aqui
        self._busy = threading.Lock()        # a vaga única: reservada no aceite
        self.action = ActionServer(
            self, ExecuteSectorScan, 'execute_sector_scan',
            execute_callback=self._execute,
            goal_callback=self._on_goal,
            cancel_callback=lambda _goal_handle: CancelResponse.ACCEPT)

    def _merged(self, params) -> tuple:
        new = {p.name: p.value for p in params}
        step_s, drain = self._pair
        return (float(new.get('step_s', step_s)),
                float(new.get('battery_per_wp', drain)))

    def _on_params(self, params) -> SetParametersResult:
        """Só confere: o rclpy ainda pode desistir da mudança depois daqui."""
        why = check_params(*self._merged(params))
        return SetParametersResult(successful=not why, reason=why)

    def _apply_params(self, params) -> None:
        """Chamado depois que a mudança foi aceita; vale a partir do próximo ponto."""
        self._pair = self._merged(params)

    def _on_goal(self, goal) -> GoalResponse:
        why = check_goal(goal)
        if why:
            self.get_logger().warning(f'meta recusada: {why}')
            return GoalResponse.REJECT
        if self.stop:
            self.get_logger().warning('meta recusada: servidor encerrando')
            return GoalResponse.REJECT
        # Reserva atômica: duas metas que chegam juntas não passam as duas.
        if not self._busy.acquire(blocking=False):
            self.get_logger().warning('meta recusada: já há uma varredura em curso')
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def _execute(self, goal_handle):
        try:
            return self._scan(goal_handle)
        finally:
            self._busy.release()             # libera a vaga em qualquer desfecho

    def _fly(self, step_s: float) -> bool:
        """Espera `step_s` em fatias de 0,05 s; False se a parada foi pedida no meio."""
        end = time.monotonic() + step_s
        while time.monotonic() < end:
            if self.stop:
                return False
            time.sleep(max(0.0, min(0.05, end - time.monotonic())))
        return True

    def _scan(self, goal_handle):
        g = goal_handle.request
        wps = plan_waypoints(g.grid_rows, g.grid_cols, g.standoff_m, g.z_min, g.z_max)
        total, captures, battery = len(wps), 0, 1.0
        self.get_logger().info(f'varredura do setor {g.sector_id}: {total} pontos')
        result = ExecuteSectorScan.Result()
        for i, _wp in enumerate(wps):
            if self.stop:
                goal_handle.abort()
                result.captures_ok, result.detail = captures, 'servidor encerrando'
                return result
            if battery < MIN_BATTERY:
                goal_handle.abort()
                result.captures_ok = captures
                result.detail = f'bateria em {battery:.0%} no ponto {i}: abortada'
                self.get_logger().warning(result.detail)
                return result
            step, drain = self._pair                 # o par do ponto, lido uma vez
            if not self._fly(step):                  # "voa" até o ponto e fotografa
                goal_handle.abort()                  # parada pedida no meio do voo
                result.captures_ok, result.detail = captures, 'servidor encerrando'
                return result
            captures += 1
            battery = round(battery - drain, 6)   # 1,0 - 16 x 0,05 = 0,1999... sem o round
            if goal_handle.is_cancel_requested:  # antes do feedback: cancelada, não publica mais
                goal_handle.canceled()
                result.captures_ok, result.detail = captures, f'cancelada após o ponto {i + 1}'
                self.get_logger().info(result.detail)
                return result
            fb = ExecuteSectorScan.Feedback(
                current_waypoint=i + 1, total_waypoints=total,
                percent=round(100.0 * (i + 1) / total, 1), captures=captures)
            goal_handle.publish_feedback(fb)
        goal_handle.succeed()
        result.success, result.captures_ok = True, captures
        result.detail = f'setor {g.sector_id} completo'
        self.get_logger().info(result.detail)
        return result


def main(args=None) -> int:
    with rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO):
        try:
            node = ScanServer()
        except ValueError as e:                  # parâmetro inválido: sai com 1, sem traceback
            rclpy.logging.get_logger('scan_server').fatal(f'parâmetro inválido: {e}')
            return 1
        for sig in (signal.SIGINT, signal.SIGTERM):
            # O sinal só PEDE a parada; a varredura em curso aborta no próximo ponto.
            signal.signal(sig, lambda signum, frame: node.stop.append(signum))
        executor = MultiThreadedExecutor(num_threads=4)   # o cancelamento precisa de thread livre
        executor.add_node(node)
        try:
            while rclpy.ok() and not (node.stop and not node._busy.locked()):
                executor.spin_once(timeout_sec=0.1)
            drain_until = time.monotonic() + 1.0     # prazo para entregar o resultado final
            while time.monotonic() < drain_until:
                executor.spin_once(timeout_sec=0.05)
        finally:
            executor.remove_node(node)               # nenhum callback novo daqui em diante
            executor.spin_once(timeout_sec=0.1)      # volta vazia: a fila das threads esvazia
            executor.shutdown()
            node.action.destroy()                    # a action antes do nó e do relógio dele
            node.destroy_node()
    return 0


if __name__ == '__main__':
    sys.exit(main())
