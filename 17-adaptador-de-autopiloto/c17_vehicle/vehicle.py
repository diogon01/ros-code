"""A interface do veículo (cap. 17).

Porte enxuto do adapters/base.py do TCC (UavAgentInterface). O original junta
no mesmo contrato o veículo, o planejamento da varredura e a câmera; aqui o
veículo só voa. Planejar é da missão; fotografar é do nó de captura (cap. 16).

Tudo em metros, no frame `map` da missão. Toda operação longa recebe um prazo
e uma função `should_stop` que a missão usa para interromper (cancelamento,
encerramento), e devolve um resultado que distingue os desfechos.

Ordem de precedência a cada passo: parada pedida, depois prazo (vencido no
instante exato também), depois chegada. Uma chegada que coincide com um
pedido de parada ou com o prazo vencido não conta como chegada. O relógio do prazo é do backend: o cinemático
conta passos do seu tempo simulado; o do Gazebo, tempo monotônico de parede.
"""
import math
import abc
import enum
from dataclasses import dataclass
from typing import Callable, Tuple


class GotoStatus(enum.Enum):
    REACHED = 'chegou'
    REJECTED = 'recusado'        # o veículo não aceitou o ponto (cerca, limite, modo)
    TIMEOUT = 'prazo vencido'    # aceitou, mas não chegou a tempo
    ABORTED = 'interrompido'     # a missão pediu para parar


@dataclass
class GotoResult:
    status: GotoStatus
    err_m: float = float('nan')   # distância final ao ponto
    detail: str = ''

    @property
    def ok(self) -> bool:
        return self.status is GotoStatus.REACHED


Never = lambda: False   # noqa: E731  should_stop padrão


def bad_timeout(timeout_s) -> str:
    """'' se o prazo é um número finito e positivo; senão, o motivo."""
    try:
        ok = math.isfinite(timeout_s) and timeout_s > 0
    except TypeError:
        ok = False
    return '' if ok else f'prazo inválido: {timeout_s!r}'


class Vehicle(abc.ABC):
    """Contrato que todo backend de veículo cumpre: simulado, Gazebo, MAVROS."""

    backend = 'abstrato'

    @abc.abstractmethod
    def ready(self) -> str:
        """'' se pronto para voar; senão, o motivo (sem pose, sem link, desarmado...)."""

    @abc.abstractmethod
    def position(self) -> Tuple[float, float, float]:
        """Posição atual (x, y, z) em `map`."""

    @abc.abstractmethod
    def battery(self) -> float:
        """Carga de 0 a 1; NaN se o backend não mede."""

    @abc.abstractmethod
    def goto(self, x: float, y: float, z: float, timeout_s: float,
             should_stop: Callable[[], bool] = Never) -> GotoResult:
        """Leva o veículo ao ponto e só volta com um desfecho."""

    @abc.abstractmethod
    def land(self, timeout_s: float, should_stop: Callable[[], bool] = Never) -> GotoResult:
        """Pousa onde está.

        REACHED quando a altura chega ao solo do backend, dentro da tolerância
        dele; REJECTED se o backend não sabe pousar (sem autopiloto).
        """

    def hold(self) -> None:
        """Para no lugar (padrão: nada a fazer)."""
