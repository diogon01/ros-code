"""Agente de varredura sobre a interface do veículo (cap. 17).

    ros2 run c17_vehicle scan_agent --ros-args -p backend:=kinematic
    ros2 run c17_vehicle scan_agent --ros-args -p backend:=gz -p use_sim_time:=true [-p capture:=true]

A mesma action ExecuteSectorScan do cap. 9, agora voando de verdade: cada
ponto é um `vehicle.goto`, e cada desfecho do veículo vira um desfecho da
action. O agente não sabe qual backend está embaixo (cinemático, Gazebo ou,
no cap. 19, MAVROS): a escolha é um parâmetro, como o make_adapter do TCC.
"""
import math
import signal
import sys
import threading
import time

import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from std_srvs.srv import Trigger
from uav_interfaces.action import ExecuteSectorScan

from c09_actions.scan_server import check_goal
from c17_vehicle.kinematic import KinematicVehicle
from c17_vehicle.vehicle import GotoStatus, bad_timeout


def plan_face(rows, cols, standoff_m, z_min, z_max, axis='y', plane=-48.0, sign=-1.0,
              spacing=5.0, center=0.0) -> list:
    """Serpentina de baixo para cima num plano a `standoff_m` da face.

    A face fica em `axis` (o eixo varrido na horizontal) e o plano dela em
    `plane` no outro eixo; `sign` diz de que lado da face o UAV fica.
    """
    normal = plane + sign * standoff_m
    hs = [center + spacing * (c - (cols - 1) / 2) for c in range(cols)]
    zs = [z_min + (z_max - z_min) * r / max(1, rows - 1) for r in range(rows)]
    wps = []
    for r, z in enumerate(zs):
        for h in (hs if r % 2 == 0 else list(reversed(hs))):
            wps.append((normal, h, z) if axis == 'y' else (h, normal, z))
    return wps


def make_vehicle(node, backend: str, uav: str, **kw):
    """Fábrica do veículo pelo nome do backend (como o make_adapter do TCC)."""
    if backend == 'kinematic':
        return KinematicVehicle(start=kw.get('start', (-68.0, 0.0, 60.0)),
                                time_scale=kw.get('time_scale', 0.0))
    if backend == 'gz':
        from c17_vehicle.gz_velocity import GzVelocityVehicle   # só com ROS e simulador
        return GzVelocityVehicle(node, uav)
    raise ValueError(f'backend desconhecido: {backend!r} (kinematic | gz)')


class ScanAgent(Node):
    def __init__(self, **kwargs) -> None:
        super().__init__('scan_agent', **kwargs)
        p = lambda n, v: self.declare_parameter(n, v).value  # noqa: E731
        self.uav = p('uav', 'uav1')
        backend = p('backend', 'kinematic')
        self.face = dict(axis=p('face_axis', 'y'), plane=p('face_plane', -48.0),
                         sign=p('normal_sign', -1.0), spacing=p('col_spacing_m', 5.0),
                         center=p('center', 0.0))
        self.goto_timeout = p('goto_timeout_s', 30.0)
        if bad_timeout(self.goto_timeout):
            raise ValueError(f'goto_timeout_s: {bad_timeout(self.goto_timeout)}')
        self.capture = p('capture', False)
        self.vehicle = self.make_vehicle(backend, time_scale=p('time_scale', 0.0),
                                         start=tuple(p('start', [-68.0, 0.0, 60.0])))
        self.stop = []
        self._busy = threading.Lock()
        # _gate decide, de forma atômica, entre aceitar um cancelamento e encerrar a meta.
        self._gate = threading.Lock()
        self._cancel_ok, self._finishing, self._pending = set(), set(), set()
        group = ReentrantCallbackGroup()
        self._cap = self.create_client(Trigger, f'/{self.uav}/capture', callback_group=group)
        self.action = ActionServer(self, ExecuteSectorScan, 'execute_sector_scan',
                                   execute_callback=self._execute, goal_callback=self._on_goal,
                                   handle_accepted_callback=self._on_accepted,
                                   cancel_callback=self._on_cancel, callback_group=group)
        self.get_logger().info(f'{self.uav}: veículo {self.vehicle.backend}, '
                               f'captura {"ligada" if self.capture else "desligada"}')

    def make_vehicle(self, backend: str, **kw):
        """Ponto de extensão: o cap. 20 acrescenta o backend do MAVROS (cap. 19)."""
        return make_vehicle(self, backend, self.uav, **kw)

    def _on_goal(self, goal) -> GoalResponse:
        # Triagem rápida; a vaga só é reservada no execute, que sempre a devolve.
        why = check_goal(goal) or self.vehicle.ready()
        if not why and self.stop:
            why = 'servidor encerrando'
        if not why and self._busy.locked():
            why = 'já há uma varredura em curso'
        if why:
            self.get_logger().warning(f'meta recusada: {why}')
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def _on_accepted(self, goal_handle) -> None:
        # Aceita e ainda não executando: o encerramento espera por ela também.
        key = bytes(goal_handle.goal_id.uuid)
        with self._gate:
            self._pending.add(key)
        try:
            goal_handle.execute()
        except Exception as err:                        # noqa: BLE001
            # Um cancelamento entre a checagem do rclpy e a transição para
            # EXECUTING torna a transição inválida; o execute roda assim mesmo
            # e fecha a meta como cancelada.
            self.get_logger().warning(f'execute sem transição ({err}); seguindo')
            self.action.notify_execute(goal_handle, self._execute)

    def _on_cancel(self, goal_handle) -> CancelResponse:
        key = bytes(goal_handle.goal_id.uuid)
        with self._gate:
            if key in self._finishing:                  # o desfecho já foi decidido
                return CancelResponse.REJECT
            self._cancel_ok.add(key)
            return CancelResponse.ACCEPT

    def busy(self) -> bool:
        with self._gate:
            return self._busy.locked() or bool(self._pending)

    def _finish(self, goal_handle, kind: str) -> str:
        """Fecha a meta com `kind` ('succeed' ou 'abort'), salvo cancelamento aceito.

        A decisão e a marca de 'encerrando' acontecem sob o mesmo lock do
        cancel_callback: um cancelamento aceito antes vira 'canceled'; um que
        chegue depois é recusado. Devolve o desfecho aplicado.
        """
        key = bytes(goal_handle.goal_id.uuid)
        with self._gate:
            canceled = key in self._cancel_ok
            self._finishing.add(key)
        if canceled:
            # O cancel_callback já aceitou; o rclpy põe a meta em CANCELING logo
            # depois, na thread dele. Esperamos essa transição: nenhum lock nosso
            # está preso, então ela vem. O teto só existe para não pendurar o nó
            # se o rclpy falhar nela.
            deadline = time.monotonic() + 30.0
            while not goal_handle.is_cancel_requested and time.monotonic() < deadline:
                time.sleep(0.01)
            if goal_handle.is_cancel_requested:
                goal_handle.canceled()
                return 'canceled'
            self.get_logger().error('cancelamento aceito sem CANCELING em 30 s; abortando')
            goal_handle.abort()
            return 'abort'
        getattr(goal_handle, kind)()
        return kind

    def _execute(self, goal_handle):
        key = bytes(goal_handle.goal_id.uuid)
        with self._gate:
            self._pending.discard(key)
            got = self._busy.acquire(blocking=False)
        try:
            if not got:                                 # duas metas passaram juntas pela triagem
                self._finish(goal_handle, 'abort')
                return ExecuteSectorScan.Result(detail='já há uma varredura em curso')
            try:
                return self._scan(goal_handle)
            finally:
                try:
                    self.vehicle.hold()
                except Exception as err:                # noqa: BLE001  a vaga sai de qualquer jeito
                    self.get_logger().error(f'hold falhou: {err}')
                finally:
                    self._busy.release()
        finally:
            with self._gate:
                self._cancel_ok.discard(key)
                self._finishing.discard(key)

    def _shoot(self, should_stop) -> str:
        """Pede a captura confirmada (cap. 16); '' se confirmou, senão o motivo.

        Uma parada pedida durante a espera devolve 'parada pedida'; o Trigger já
        enviado ainda pode terminar e gravar a foto do lado do nó de captura.
        """
        ready_by = time.monotonic() + 2.0
        while not self._cap.wait_for_service(timeout_sec=0.1):
            if should_stop():
                return 'parada pedida'
            if time.monotonic() >= ready_by:
                return f'serviço /{self.uav}/capture indisponível'
        arrived = []
        done = threading.Event()
        with self._gate:                                # disparo e cancelamento não se cruzam
            if should_stop():
                return 'parada pedida'
            future = self._cap.call_async(Trigger.Request())
        future.add_done_callback(lambda _f: (arrived.append(time.monotonic()), done.set()))
        deadline = time.monotonic() + 10.0
        while not done.is_set():
            left = deadline - time.monotonic()
            if should_stop() or left <= 0:
                self._cap.remove_pending_request(future)
                return 'parada pedida' if should_stop() else 'captura sem resposta em 10 s'
            done.wait(min(0.1, left))
        if arrived[0] >= deadline:                      # chegou, mas depois do prazo
            return 'captura sem resposta em 10 s'
        resp = future.result()
        if resp.success:
            return ''
        return resp.message or 'captura recusada sem motivo'

    def _scan(self, goal_handle):
        g = goal_handle.request
        wps = plan_face(g.grid_rows, g.grid_cols, g.standoff_m, g.z_min, g.z_max, **self.face)
        total, captures = len(wps), 0
        result = ExecuteSectorScan.Result()
        self.get_logger().info(f'varredura do setor {g.sector_id}: {total} pontos')
        key = bytes(goal_handle.goal_id.uuid)
        stop_now = lambda: (bool(self.stop) or key in self._cancel_ok  # noqa: E731
                            or goal_handle.is_cancel_requested)

        def end(kind, detail):
            result.captures_ok = captures
            done = self._finish(goal_handle, 'abort')
            if done == 'canceled' and kind != 'canceled':
                detail = f'cancelada ({detail})'
            result.detail = detail
            (self.get_logger().info if done == 'canceled' else self.get_logger().error)(detail)
            return result

        def interrupted(where):
            if key in self._cancel_ok or goal_handle.is_cancel_requested:
                return end('canceled', f'cancelada {where}')
            return end('aborted', f'servidor encerrando {where}')

        for i, (x, y, z) in enumerate(wps):
            if stop_now():
                return interrupted(f'antes do ponto {i + 1}')
            res = self.vehicle.goto(x, y, z, self.goto_timeout, stop_now)
            if res.status is GotoStatus.ABORTED and stop_now():
                return interrupted(f'a caminho do ponto {i + 1}')
            if not res.ok:
                return end('aborted', f'ponto {i + 1} {res.status.value}: {res.detail}')
            if self.capture:
                why = self._shoot(stop_now)
                if stop_now():
                    return interrupted(f'na captura do ponto {i + 1}')
                if why:
                    return end('aborted', f'captura não confirmada no ponto {i + 1}: {why}')
                captures += 1
            goal_handle.publish_feedback(ExecuteSectorScan.Feedback(
                current_waypoint=i + 1, total_waypoints=total,
                percent=round(100.0 * (i + 1) / total, 1), captures=captures))
            self.get_logger().info(f'ponto {i + 1}/{total} em ({x:.1f}, {y:.1f}, {z:.1f}), '
                                   f'erro {res.err_m:.2f} m')
        if stop_now():
            return interrupted('depois do último ponto')
        result.captures_ok = captures
        done = self._finish(goal_handle, 'succeed')
        if done != 'succeed':                           # cancelado no último instante (ou aborto)
            result.detail = ('cancelada depois do último ponto' if done == 'canceled'
                             else 'cancelamento sem transição; abortada depois do último ponto')
            (self.get_logger().info if done == 'canceled' else self.get_logger().error)(result.detail)
            return result
        result.success, result.detail = True, f'setor {g.sector_id} completo'
        self.get_logger().info(result.detail)
        return result


def main(args=None) -> int:
    with rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO):
        try:
            node = ScanAgent()
        except ValueError as err:
            print(f'[FATAL] {err}', file=sys.stderr)
            return 1
        for sig in (signal.SIGINT, signal.SIGTERM):
            signal.signal(sig, lambda signum, frame: node.stop.append(signum))
        executor = MultiThreadedExecutor(num_threads=4)
        executor.add_node(node)
        try:
            quiet_since = None                          # parado e sem meta há quanto tempo?
            while rclpy.ok():
                executor.spin_once(timeout_sec=0.1)
                if not node.stop or node.busy():
                    quiet_since = None
                    continue
                quiet_since = quiet_since or time.monotonic()
                # 0,5 s quieto: entrega resultados pendentes e pega meta recém-aceita
                if time.monotonic() - quiet_since > 0.5:
                    break
        finally:
            executor.remove_node(node)
            executor.spin_once(timeout_sec=0.1)
            executor.shutdown()
            node.action.destroy()
            node.destroy_node()
    return 0


if __name__ == '__main__':
    sys.exit(main())
