"""A missão de um UAV (cap. 20): decola, varre um setor pela action e tenta pousar.

    ros2 run c20_mission mission --ros-args -p use_sim_time:=true -p backend:=mavros
        [-p rows:=2] [-p cols:=3] [-p standoff_m:=20.0] [-p z_min:=20.0] [-p z_max:=25.0]

Um processo, dois papéis. O nó é o agente de varredura do cap. 17 com o
adaptador MAVROS do cap. 19 (servidor da action). O fio principal é a missão:
espera a prontidão, decola, manda a meta para a própria action como qualquer
cliente mandaria, espera o resultado e pousa. Se decolou (ou tentou), para o
agente, tenta pousar em qualquer desfecho e só diz "no chão" com o pouso
confirmado.

Parar: o PRIMEIRO SIGINT/SIGTERM neste processo cancela a varredura e tenta pousar; o
segundo interrompe também o pouso. Ctrl+C no terminal do launch não serve para
isso: o launch encerra todos os processos, inclusive o MAVROS, e o pouso não
tem a quem falar. Use `kill -INT <pid do mission>`.

Código de saída: 0 só se a varredura terminou com sucesso E o pouso foi
confirmado. Nas nossas execuções, o `ros2 launch` saiu com 0 também quando a
missão falhou (o encerramento é pedido pela missão); o código que vale é o do
nó `mission`.
"""
import collections
import math
import signal
import sys
import threading
import time

import rclpy
from action_msgs.msg import GoalStatus
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.signals import SignalHandlerOptions
from uav_interfaces.action import ExecuteSectorScan

from c17_vehicle.scan_agent import ScanAgent
from c17_vehicle.vehicle import GotoStatus

STATUS = {GoalStatus.STATUS_SUCCEEDED: 'SUCCEEDED', GoalStatus.STATUS_ABORTED: 'ABORTED',
          GoalStatus.STATUS_CANCELED: 'CANCELED'}


def tilt_deg(q) -> float:
    """Inclinação do corpo (ângulo entre o z do corpo e a vertical), em graus; nan se
    o quatérnio não é finito ou não é unitário."""
    c = (q.x, q.y, q.z, q.w)
    if not all(math.isfinite(v) for v in c) or abs(sum(v * v for v in c) - 1.0) > 1e-3:
        return math.nan
    zz = 1.0 - 2.0 * (q.x * q.x + q.y * q.y)       # z do corpo no mundo (3ª coluna)
    return math.degrees(math.acos(max(-1.0, min(1.0, zz))))


def settle(v, should_stop, max_tilt, max_speed, hold, timeout,
           clock=time.monotonic, sleep=time.sleep, window_s=0.5):
    """Espera o UAV ficar parado (velocidade) e nivelado (inclinação) por `hold` s.

    Uma amostra por passo e a precedência do contrato: parada, prazo, telemetria,
    critério. A velocidade é a MAIOR entre poses consecutivas distintas da janela
    (uma pose repetida do cache não conta; ida e volta não se anulam).
    Devolve (motivo, resumo): motivo '' quando estabilizou."""
    for name, val in (('max_tilt', max_tilt), ('max_speed', max_speed), ('hold', hold),
                      ('timeout', timeout)):
        if not (math.isfinite(val) and val > 0):
            return f'parâmetro do portão inválido: {name}={val}', ''
    t0 = clock()
    window = collections.deque()                 # (chegada da pose, posição), sem repetidas
    max_gap = 0.3                                # pose a 6–10 Hz aqui; buraco maior reinicia
    since, tilt, speed = None, math.nan, math.nan
    while True:
        if should_stop():
            return 'parada pedida', ''
        now = clock()
        if now - t0 >= timeout:
            return (f'não estabilizou em {timeout:.0f} s '
                    f'(inclinação {tilt:.1f}°, velocidade {speed:.2f} m/s)'), ''
        s = v.sample()
        why = v.flying_problem(s)
        if why:
            return f'no voo: {why}', ''
        tilt = tilt_deg(s['pose'].pose.orientation)
        arrived = s.get('pose_t', now)            # chegada da pose (relógio monotônico)
        if window and arrived - window[-1][0] > max_gap:
            window.clear()                       # buraco na telemetria: recomeça a janela
            since = None
        if not window or arrived > window[-1][0]:
            window.append((arrived, v.map_position(s)))
        while arrived - window[0][0] > window_s:
            window.popleft()
        pairs = list(zip(window, list(window)[1:]))
        span = window[-1][0] - window[0][0]
        fresh = now - window[-1][0] <= max_gap             # a última pose nova é recente
        speed = (max(math.dist(b[1], a[1]) / (b[0] - a[0]) for a, b in pairs)
                 if pairs and fresh and span >= 0.8 * window_s else math.nan)
        ok = tilt <= max_tilt and speed <= max_speed          # nan -> False
        since = (since if since is not None else now) if ok else None
        if since is not None and now - since >= hold:
            x, y, z = window[-1][1]
            return '', (f'estável em {now - t0:.1f} s (inclinação {tilt:.1f}°, '
                        f'velocidade {speed:.2f} m/s); EKF em map ({x:.2f}, {y:.2f}, {z:.2f})')
        sleep(0.05)


class MissionAgent(ScanAgent):
    """O agente do cap. 17 com mais um backend (o ArduCopter via MAVROS) e um
    portão de estabilidade antes de cada captura."""

    def __init__(self, **kwargs) -> None:
        super().__init__(**kwargs)
        p = lambda n, v: self.declare_parameter(n, v).value  # noqa: E731
        # Portão: parado (velocidade) e nivelado (inclinação) por `settle_hold_s` seguidos.
        self.settle = dict(max_tilt=p('settle_max_tilt_deg', 2.0),
                           max_speed=p('settle_max_speed', 0.2),
                           hold=p('settle_hold_s', 1.0), timeout=p('settle_timeout_s', 10.0))

    def make_vehicle(self, backend: str, **kw):
        if backend == 'mavros':
            from c19_mavros.mavros_vehicle import MavrosVehicle
            origin = self.declare_parameter('origin', [-68.0, 0.0, 0.0]).value
            return MavrosVehicle(self, self.uav, origin=tuple(origin))
        return super().make_vehicle(backend, **kw)

    def _settled(self, should_stop) -> str:
        """'' quando o UAV fica parado e nivelado; senão, o motivo."""
        if not hasattr(self.vehicle, 'sample'):          # backends sem atitude: sem portão
            return ''
        why, info = settle(self.vehicle, should_stop, **self.settle)
        if not why:
            self.get_logger().info(info)
        return why

    def _shoot(self, should_stop) -> str:
        why = self._settled(should_stop)
        if why:
            return why
        return super()._shoot(should_stop)


def wait_future(fut, timeout_s, should_stop=lambda: False):
    """Espera um future do rclpy (o executor roda em outro fio); None se não veio."""
    done = threading.Event()
    fut.add_done_callback(lambda _f: done.set())
    deadline = time.monotonic() + timeout_s
    while not done.wait(0.1):
        if should_stop() or time.monotonic() >= deadline:
            return None
    return fut.result()


def scan(node, goal, scan_s, should_stop) -> tuple:
    """Manda a meta à própria action e espera; (sucesso, detalhe)."""
    client = ActionClient(node, ExecuteSectorScan, 'execute_sector_scan')
    try:
        if not client.wait_for_server(timeout_sec=5.0):
            return False, 'servidor da action não apareceu'
        handle = wait_future(client.send_goal_async(goal), 5.0)
        if handle is None or not handle.accepted:
            return False, 'meta recusada pelo agente'
        res = wait_future(handle.get_result_async(), scan_s, should_stop)
        if res is None:                         # parada ou prazo: cancela e espera o fim
            node.get_logger().warning('cancelando a varredura')
            wait_future(handle.cancel_goal_async(), 5.0)
            res = wait_future(handle.get_result_async(), 30.0)
        if res is None:
            # Pousa mesmo assim: fora de GUIDED, o goto do agente interrompe sozinho.
            return False, 'varredura sem resultado depois do cancelamento'   # fly() para o agente
        node.get_logger().info(f'varredura: {STATUS.get(res.status, res.status)}, '
                               f'{res.result.captures_ok} capturas, {res.result.detail}')
        return (res.status == GoalStatus.STATUS_SUCCEEDED and res.result.success,
                res.result.detail)
    finally:
        client.destroy()


def fly(node, stop) -> int:
    """Uma saída só: todo desfecho passa pelo resumo final."""
    log, v = node.get_logger(), node.vehicle
    p = lambda n, d: node.declare_parameter(n, d).value  # noqa: E731
    goal = ExecuteSectorScan.Goal(sector_id=p('sector_id', 'W1'), grid_rows=p('rows', 2),
                                  grid_cols=p('cols', 3), standoff_m=p('standoff_m', 20.0),
                                  z_min=p('z_min', 20.0), z_max=p('z_max', 25.0))
    ready_s, scan_s = p('ready_s', 120.0), p('scan_s', 600.0)
    first = lambda: bool(stop)                  # noqa: E731  1º sinal: para a varredura
    signals = lambda: sum(1 for s in stop if s != 'pouso')   # noqa: E731
    second = lambda: signals() >= 2             # noqa: E731  2º sinal: para até o pouso

    scan_ok, detail, tried_takeoff, ground = False, '', False, 'não saiu do chão'
    try:
        t0 = time.monotonic()
        while v.ready() and not first() and time.monotonic() - t0 < ready_s:
            time.sleep(0.5)
        why = v.ready()
        if why or first():
            detail = f'missão não começou: {why or "parada pedida"}'
        else:
            log.info(f'pronto em {time.monotonic() - t0:.1f} s')
            tried_takeoff = True
            r = v.takeoff(goal.z_min, 90.0, first)
            log.info(f'decolagem: {r.status.value}{", " + r.detail if r.detail else ""}')
            if not r.ok:
                detail = f'decolagem {r.status.value}: {r.detail}'
            else:
                scan_ok, detail = scan(node, goal, scan_s, first)
    finally:
        if tried_takeoff:
            # Antes do LAND, nenhuma meta pode continuar voando: o agente para qualquer
            # meta (inclusive uma aceita tarde) e recusa novas; esperamos ele ficar livre.
            stop.append('pouso')
            t1 = time.monotonic()
            while node.busy() and time.monotonic() - t1 < 10.0 and not second():
                time.sleep(0.1)
            if node.busy():
                log.warning('o agente ainda tem meta ativa; pousando mesmo assim')
            # Tenta pousar em qualquer desfecho; "no chão" só com o pouso confirmado.
            land = v.land(120.0, second)
            log.info(f'pouso: {land.status.value}{", " + land.detail if land.detail else ""}')
            ground = 'no chão' if land.status is GotoStatus.REACHED else 'pouso NÃO confirmado'
    ok = scan_ok and ground == 'no chão'
    (log.info if ok else log.error)(f'missão {"completa" if ok else "falhou"}: {detail}; {ground}')
    return 0 if ok else 1


def main(args=None) -> int:
    with rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO):
        try:
            node = MissionAgent()
        except ValueError as err:
            print(f'[FATAL] {err}', file=sys.stderr)
            return 1
        stop = node.stop                        # o mesmo pedido de parada do agente
        for sig in (signal.SIGINT, signal.SIGTERM):
            signal.signal(sig, lambda signum, frame: stop.append(signum))
        executor = MultiThreadedExecutor(num_threads=4)
        executor.add_node(node)
        spinner = threading.Thread(target=executor.spin, daemon=True)
        spinner.start()
        try:
            code = fly(node, stop)
        finally:
            # DEC-015: o nó sai do executor, o executor para, o fio termina; só então destrói.
            executor.remove_node(node)
            # wait_for_threads=False: o padrão (True) espera o pool de threads sem prazo.
            drained = executor.shutdown(timeout_sec=5.0, wait_for_threads=False)
            spinner.join(timeout=5.0)
            if drained and not spinner.is_alive():    # não destrói um nó que ainda gira
                node.action.destroy()
                node.destroy_node()
            else:
                print('mission: executor não parou em 5 s; saindo sem destruir o nó',
                      file=sys.stderr)
                code = 2
    return code


if __name__ == '__main__':
    sys.exit(main())
