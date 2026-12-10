"""Voo de conferência do adaptador MAVROS (cap. 19).

    ros2 run c19_mavros flight_check --ros-args -p use_sim_time:=true [-p uav:=uav1]
        [-p ready_s:=60.0] [-p z:=10.0] [-p pause_s:=0.0]

Espera a prontidão, decola, vai a dois pontos e pousa, sempre pelo contrato do
cap. 17, e imprime o desfecho e o tempo de parede de cada etapa. Sai com 0 se
todas chegaram; com 1 no primeiro desfecho diferente de REACHED. `pause_s` > 0
põe uma etapa "pairar" depois da decolagem: a janela da falha controlada.

Encerramento (DEC-015): sinais só pedem parada; no fim, o nó sai do executor,
o executor para, o fio dele termina, e só então o nó é destruído.
"""
import signal
import sys
import threading
import time

import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions

from c19_mavros.mavros_vehicle import MavrosVehicle


def run(node, vehicle, z, ready_s, pause_s, stop) -> int:
    log = node.get_logger()
    should_stop = lambda: bool(stop)  # noqa: E731
    t0 = time.monotonic()
    while vehicle.ready():
        if should_stop() or time.monotonic() - t0 > ready_s:
            log.error(f'não ficou pronto em {ready_s:.0f} s: {vehicle.ready()}')
            return 1
        time.sleep(0.5)
    log.info(f'pronto em {time.monotonic() - t0:.1f} s; posição em map '
             f'({", ".join(f"{c:.2f}" for c in vehicle.position())}); '
             f'último aviso do autopiloto: {vehicle.last_text("") or "nenhum"}')
    x0, y0, _ = vehicle.position()
    steps = [('decolar', lambda: vehicle.takeoff(z, 90.0, should_stop))]
    if pause_s > 0:
        steps.append(('pairar', lambda: vehicle.hover(pause_s, should_stop)))
    steps += [('ponto A', lambda: vehicle.goto(x0, y0 + 5.0, z + 5.0, 30.0, should_stop)),
             ('ponto B', lambda: vehicle.goto(x0, y0 - 5.0, z + 5.0, 30.0, should_stop)),
             ('pousar', lambda: vehicle.land(90.0, should_stop))]
    for name, step in steps:
        t = time.monotonic()
        r = step()
        log.info(f'{name}: {r.status.value} em {time.monotonic() - t:.1f} s, '
                 f'erro {r.err_m:.2f} m{", " + r.detail if r.detail else ""}')
        if not r.ok:
            return 1
    b = vehicle.battery_msg()
    log.info(f'bateria: {vehicle.battery():.2f}' + (
        f' ({b.voltage:.2f} V, percentage {b.percentage})' if b is not None else ' (sem mensagem)'))
    return 0


def main(args=None) -> int:
    with rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO):
        node = Node('flight_check')
        uav = node.declare_parameter('uav', 'uav1').value
        z = node.declare_parameter('z', 10.0).value
        ready_s = node.declare_parameter('ready_s', 60.0).value
        pause_s = node.declare_parameter('pause_s', 0.0).value
        origin = node.declare_parameter('origin', [-68.0, 0.0, 0.0]).value
        vehicle = MavrosVehicle(node, uav, origin=tuple(origin))
        stop = []
        for sig in (signal.SIGINT, signal.SIGTERM):
            signal.signal(sig, lambda signum, frame: stop.append(signum))
        executor = MultiThreadedExecutor(num_threads=4)
        executor.add_node(node)
        spinner = threading.Thread(target=executor.spin, daemon=True)
        spinner.start()
        try:
            code = run(node, vehicle, z, ready_s, pause_s, stop)
        finally:
            executor.remove_node(node)
            # wait_for_threads=False: o padrão (True) espera o pool de threads sem prazo.
            drained = executor.shutdown(timeout_sec=5.0, wait_for_threads=False)
            spinner.join(timeout=5.0)
            if not drained or spinner.is_alive():  # não destrói um nó que ainda gira
                print('flight_check: executor não parou em 5 s; saindo sem destruir o nó',
                      file=sys.stderr)
                return 2
            node.destroy_node()
    return code


if __name__ == '__main__':
    sys.exit(main())
