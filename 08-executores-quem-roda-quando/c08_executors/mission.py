"""Missão mínima do cap. 8: visitar pontos chamando o serviço `goto` do cap. 7.

O mesmo nó roda de quatro jeitos (parâmetro `mode`):
  naive  -> chamada síncrona dentro do timer, executor de uma thread: trava.
  mt     -> MultiThreadedExecutor + grupos de callback separados: funciona.
  async  -> callback `async` com `await call_async`: funciona numa thread só.
  thread -> o porte: executor numa thread, a missão na thread principal.

Um timer de 0,1 s (o "pulso") conta quantas vezes rodou. Se o pulso para
enquanto a missão espera, o nó está bloqueado.
"""
import signal
import sys
import threading
import time

import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from uav_interfaces.srv import GotoWaypoint

WAYPOINTS = [(0.0, 0.0, 10.0), (5.0, 0.0, 10.0), (5.0, 5.0, 10.0)]
CALL_TIMEOUT_S = 3.0


class Mission(Node):
    def __init__(self, **kwargs) -> None:
        super().__init__('mission', **kwargs)
        self.mode = self.declare_parameter('mode', 'naive').value
        self.beats = 0
        self.results = []          # (ponto, 'chegou' | 'recusado' | 'travado', pulsos)
        self._next = 0
        self._busy = False
        self.done = threading.Event()
        self.stop = []                  # pedido de parada: o tratador de sinal anota aqui
        self._pending = None            # (future, início) da chamada async em curso

        # Grupos separados: no executor de várias threads, o timer da missão e
        # a resposta do serviço podem rodar ao mesmo tempo. Na thread única,
        # os grupos não mudam nada.
        self._cli = self.create_client(
            GotoWaypoint, 'goto',
            callback_group=MutuallyExclusiveCallbackGroup())
        self.create_timer(0.1, self._beat,
                          callback_group=MutuallyExclusiveCallbackGroup())
        if self.mode in ('naive', 'mt'):
            self.create_timer(0.5, self._tick_sync)
        elif self.mode == 'async':
            self.create_timer(0.5, self._tick_async)

    def _beat(self) -> None:
        self.beats += 1
        # Vigia do modo async: o await não tem prazo próprio. Vencido o prazo,
        # o pedido sai da lista do cliente e o future é cancelado; o await
        # acorda com None.
        if self._pending is not None:
            future, started = self._pending
            if not future.done() and time.monotonic() - started > CALL_TIMEOUT_S:
                self._cli.remove_pending_request(future)
                future.cancel()

    # ---- naive e mt: chamada síncrona dentro do callback ----
    def _tick_sync(self) -> None:
        if self.stop or self._next >= len(WAYPOINTS):
            return
        self._busy = True
        wp = WAYPOINTS[self._next]
        before = self.beats
        try:
            resp = self._cli.call(GotoWaypoint.Request(x=wp[0], y=wp[1], z=wp[2]),
                                  timeout_sec=CALL_TIMEOUT_S)
            outcome = 'chegou' if resp.reached else 'recusado'
        except TimeoutError:
            outcome = 'travado'
        finally:
            self._busy = False
        self._record(wp, outcome, self.beats - before)

    # ---- async: o callback é uma corrotina ----
    async def _tick_async(self) -> None:
        if self.stop or self._next >= len(WAYPOINTS):
            return
        self._busy = True        # o laço de main() não sai com um ponto em curso
        wp = WAYPOINTS[self._next]
        before = self.beats
        try:
            future = self._cli.call_async(GotoWaypoint.Request(x=wp[0], y=wp[1], z=wp[2]))
            self._pending = (future, time.monotonic())
            resp = await future
        finally:
            self._pending = None
            self._busy = False
        if resp is None:
            outcome = 'travado'                  # cancelado pela vigia do _beat
        else:
            outcome = 'chegou' if resp.reached else 'recusado'
        self._record(wp, outcome, self.beats - before)

    # ---- thread: a missão é um laço comum, fora do executor ----
    def run_blocking(self) -> None:
        while self._next < len(WAYPOINTS) and not self.stop:
            wp = WAYPOINTS[self._next]
            before = self.beats
            try:
                resp = self._cli.call(GotoWaypoint.Request(x=wp[0], y=wp[1], z=wp[2]),
                                      timeout_sec=CALL_TIMEOUT_S)
                outcome = 'chegou' if resp.reached else 'recusado'
            except TimeoutError:
                outcome = 'travado'
            self._record(wp, outcome, self.beats - before)

    def _record(self, wp, outcome: str, beats: int) -> None:
        self.results.append((wp, outcome, beats))
        self.get_logger().info(f'{self.mode}: {wp} -> {outcome} '
                               f'(pulsos durante a espera: {beats})')
        self._next += 1
        if self._next >= len(WAYPOINTS):
            self.done.set()


def make_executor(mode: str):
    # Quatro threads explícitas: o padrão é uma por CPU disponível, e numa
    # máquina (ou contêiner) com uma CPU só o modo mt voltaria a travar.
    if mode in ('mt', 'thread'):
        return MultiThreadedExecutor(num_threads=4)
    return SingleThreadedExecutor()


def main(args=None) -> int:
    with rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO):
        node = Mission()
        for sig in (signal.SIGINT, signal.SIGTERM):
            # O sinal só PEDE a parada; a missão e o laço conferem o pedido.
            signal.signal(sig, lambda signum, frame: node.stop.append(signum))
        if not node._cli.wait_for_service(timeout_sec=5.0):
            node.get_logger().error('serviço goto indisponível')
            return 1
        executor = make_executor(node.mode)
        executor.add_node(node)
        spinner = None
        try:
            if node.mode == 'thread':
                spinner = threading.Thread(target=executor.spin, daemon=True)
                spinner.start()
                node.run_blocking()
            else:
                while rclpy.ok() and not node.done.is_set():
                    if node.stop and not node._busy:
                        break       # parada pedida e nenhum ponto em andamento
                    executor.spin_once(timeout_sec=0.1)
        finally:
            executor.remove_node(node)       # nenhum callback novo daqui em diante
            if spinner is None:
                executor.spin_once(timeout_sec=0.1)   # volta vazia: a fila esvazia
            executor.shutdown()              # espera os callbacks em andamento
            if spinner is not None:
                spinner.join(timeout=2.0)    # a thread do spin termina antes do contexto
                if spinner.is_alive():
                    node.get_logger().warning('a thread do executor não terminou em 2 s')
    return 0


if __name__ == '__main__':
    sys.exit(main())
