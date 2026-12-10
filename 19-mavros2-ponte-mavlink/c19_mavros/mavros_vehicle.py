"""O terceiro adaptador do cap. 17: o veículo é o ArduCopter, via MAVROS 2 (cap. 19).

Fala só com tópicos e serviços do MAVROS em /<uav>/mavros/...:
  estado      State, ExtendedState, local_position/pose, statustext/recv, battery
  comandos    set_mode, cmd/arming, cmd/takeoff, setpoint_position/local

Frames: a pose local do MAVROS é ENU com origem na origem do EKF (o ponto de
partida, neste laboratório). `origin` é essa origem expressa em `map`; com o
modelo do upstream (gazeboXYZToNED 180 0 90), o x do mundo é leste, então map
e local diferem só por essa translação. O setpoint vai com orientação
identidade: yaw 0 em ENU, nariz para leste; o plugin do MAVROS converte para
LOCAL_NED.

Regras do adaptador:
- toda decisão usa telemetria FRESCA: estado e pose recebidos há pouco (e, para
  confirmar um pedido, recebidos depois dele); cache velho não confirma nada;
- nenhum comando sai com parada pedida ou prazo vencido, exceto o hold() de quem
  sai de um goto (é o próprio "pare aqui", e só com telemetria fresca);
- cada passo de espera usa UMA amostra e a precedência do contrato: parada,
  prazo, perda de telemetria ou de modo, chegada;
- REJECTED só quando o autopiloto (ou o próprio adaptador, antes de mandar
  qualquer coisa) recusa; silêncio é TIMEOUT, parada é ABORTED.
"""
import math
import threading
import time

from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import ExtendedState, State, StatusText
from mavros_msgs.srv import CommandBool, CommandTOL, SetMode
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import BatteryState

from c17_vehicle.vehicle import GotoResult, GotoStatus, Never, Vehicle, bad_timeout

ON_GROUND = ExtendedState.LANDED_STATE_ON_GROUND
# Recusas de arm que passam sozinhas com o tempo (EKF/GPS ainda convergindo): o
# motivo, depois de "PreArm: ", precisa COMEÇAR por uma destas. Só a primeira foi
# observada nas nossas rodadas; as outras são suposição conservadora, e a insistência
# continua limitada pelo prazo do takeoff. Qualquer outro PreArm é recusa de verdade.
TRANSIENT_PREARM = ('need position estimate', 'ekf', 'gps', 'ahrs', 'waiting for')
# Recusas sem PreArm nenhum: insistimos poucas vezes e desistimos com o motivo.
MAX_SILENT_REFUSALS = 3


def transient(text: str) -> bool:
    """True só para um PreArm cujo motivo passa com o tempo."""
    t = text.lower()
    if not t.startswith('prearm'):
        return False
    reason = t[len('prearm'):].lstrip(': ')
    return reason.startswith(TRANSIENT_PREARM)


class MavrosVehicle(Vehicle):
    backend = 'ArduCopter via MAVROS 2'

    def __init__(self, node, uav: str, origin=(-68.0, 0.0, 0.0), tol=0.5, rate_hz=10.0,
                 fence=((-300.0, -300.0, 2.0), (300.0, 300.0, 120.0)), pose_max_age=1.0,
                 state_max_age=3.0):
        self.node, self.ns = node, f'/{uav}/mavros'
        self.origin, self.tol, self.period = tuple(origin), tol, 1.0 / rate_hz
        self.fence, self.pose_max_age, self.state_max_age = fence, pose_max_age, state_max_age
        self._lock = threading.Lock()
        self._state = self._ext = self._pose = self._batt = None
        self._t = {'state': -1e9, 'ext': -1e9, 'pose': -1e9}   # instante de parede da chegada
        self.sent_at = -1e9                               # último pedido de serviço enviado
        self.texts = []                                   # (instante, texto) dos STATUSTEXT
        g = ReentrantCallbackGroup()
        sub = node.create_subscription
        sub(State, f'{self.ns}/state', lambda m: self._set('state', m), 10, callback_group=g)
        sub(ExtendedState, f'{self.ns}/extended_state', lambda m: self._set('ext', m), 10,
            callback_group=g)
        sub(PoseStamped, f'{self.ns}/local_position/pose', lambda m: self._set('pose', m),
            qos_profile_sensor_data, callback_group=g)
        sub(StatusText, f'{self.ns}/statustext/recv', self._on_text, qos_profile_sensor_data,
            callback_group=g)
        sub(BatteryState, f'{self.ns}/battery', self._on_batt, qos_profile_sensor_data,
            callback_group=g)
        self._sp = node.create_publisher(PoseStamped, f'{self.ns}/setpoint_position/local', 10)
        cli = node.create_client
        self._mode = cli(SetMode, f'{self.ns}/set_mode', callback_group=g)
        self._arm = cli(CommandBool, f'{self.ns}/cmd/arming', callback_group=g)
        self._tko = cli(CommandTOL, f'{self.ns}/cmd/takeoff', callback_group=g)

    # ---------- entrada ----------
    def _set(self, name, msg):
        with self._lock:
            setattr(self, f'_{name}', msg)
            self._t[name] = time.monotonic()

    def _on_batt(self, msg):
        with self._lock:
            self._batt = msg

    def _on_text(self, msg):
        with self._lock:
            self.texts.append((time.monotonic(), msg.text))
            del self.texts[:-20]

    def sample(self) -> dict:
        """Uma amostra coerente da telemetria, com as idades."""
        now = time.monotonic()
        with self._lock:
            return {'state': self._state, 'ext': self._ext, 'pose': self._pose,
                    'state_t': self._t['state'], 'ext_t': self._t['ext'],
                    'pose_t': self._t['pose'],
                    'state_age': now - self._t['state'], 'pose_age': now - self._t['pose'],
                    'ext_age': now - self._t['ext']}

    def last_text(self, prefix='PreArm', since=-1e9) -> str:
        with self._lock:
            return next((t for at, t in reversed(self.texts)
                         if t.startswith(prefix) and at >= since), '')

    # ---------- conversões ----------
    def to_local(self, x, y, z):
        ox, oy, oz = self.origin
        return x - ox, y - oy, z - oz

    def to_map(self, e, n, u):
        ox, oy, oz = self.origin
        return e + ox, n + oy, u + oz

    def _pos(self, s) -> tuple:
        if s['pose'] is None:
            return (math.nan, math.nan, math.nan)
        p = s['pose'].pose.position
        return self.to_map(p.x, p.y, p.z)

    # ---------- telemetria ----------
    def _link_problem(self, s) -> str:
        """'' se estado e pose estão frescos e conectados; senão, o motivo."""
        st = s['state']
        if st is None or s['state_age'] > self.state_max_age:
            return f'sem estado recente do MAVROS ({self.ns}/state)'
        if not st.connected:
            return 'MAVROS sem conexão com o autopiloto'
        if s['pose'] is None:
            return f'sem pose local em {self.ns}/local_position/pose (taxas SR0_*?)'
        if s['pose_age'] > self.pose_max_age:
            return f'pose local parada há {s["pose_age"]:.1f} s'
        if not all(math.isfinite(c) for c in self._pos(s)):
            return 'pose local inválida (não finita)'
        return ''

    def _flying_problem(self, s) -> str:
        why = self._link_problem(s)
        if why:
            return why
        if not s['state'].armed:
            return 'veículo desarmou'
        if s['state'].mode != 'GUIDED':
            return f'veículo saiu de GUIDED ({s["state"].mode})'
        return ''

    # Para quem precisa decidir sobre a mesma amostra (o portão do cap. 20).
    def flying_problem(self, s) -> str:
        return self._flying_problem(s)

    def map_position(self, s) -> tuple:
        return self._pos(s)

    # ---------- contrato ----------
    def ready(self) -> str:
        return self._link_problem(self.sample())

    def position(self):
        s = self.sample()
        if s['pose'] is None or s['pose_age'] > self.pose_max_age:
            return (math.nan, math.nan, math.nan)
        return self._pos(s)

    def battery(self) -> float:
        with self._lock:
            b = self._batt
        if b is None or not math.isfinite(b.percentage) or b.percentage < 0:
            return math.nan
        return float(b.percentage)

    def battery_msg(self):
        with self._lock:
            return self._batt

    # ---------- serviços ----------
    def _call(self, client, req, deadline, should_stop):
        """Chama um serviço do MAVROS. Devolve (resposta, motivo): motivo '' se respondeu,
        'stop' ou 'timeout' se não. Não envia nada com parada pedida ou prazo vencido."""
        while not client.wait_for_service(timeout_sec=0.1):
            if should_stop():
                return None, 'stop'
            if time.monotonic() >= deadline:
                return None, 'timeout'
        if should_stop():
            return None, 'stop'
        if time.monotonic() >= deadline:
            return None, 'timeout'
        done = threading.Event()
        self.sent_at = time.monotonic()            # avisos do autopiloto contam daqui
        fut = client.call_async(req)
        fut.add_done_callback(lambda _f: done.set())
        while not done.wait(0.05):
            if should_stop() or time.monotonic() >= deadline:
                client.remove_pending_request(fut)
                return None, 'stop' if should_stop() else 'timeout'
        # A resposta chegou, mas a parada ou o prazo podem ter vencido enquanto isso:
        # quem chamou não deve dar o próximo passo.
        if should_stop():
            return None, 'stop'
        if time.monotonic() >= deadline:
            return None, 'timeout'
        return fut.result(), ''

    def _fresh_state(self, s, after) -> bool:
        """Estado recebido depois de `after`, ainda recente e conectado."""
        return (s['state'] is not None and s['state_t'] > after
                and s['state_age'] <= self.state_max_age and s['state'].connected)

    def _wait(self, cond, deadline, should_stop) -> str:
        """Espera cond(amostra); '' se aconteceu, 'stop' ou 'timeout'."""
        while True:
            if should_stop():
                return 'stop'
            if time.monotonic() >= deadline:
                return 'timeout'
            if cond(self.sample()):
                return ''
            time.sleep(0.05)

    @staticmethod
    def _status(why) -> GotoStatus:
        return GotoStatus.ABORTED if why == 'stop' else GotoStatus.TIMEOUT

    def set_mode(self, mode: str, deadline, should_stop) -> str:
        """Pede o modo e espera um `state` RECEBIDO DEPOIS do pedido confirmá-lo.
        Devolve '' se confirmou, 'stop', 'timeout' ou 'recusado'."""
        while True:
            r, why = self._call(self._mode, SetMode.Request(custom_mode=mode), deadline,
                                should_stop)
            if why:
                return why
            if not r.mode_sent:
                return 'recusado'
            answered = time.monotonic()
            # mode_sent diz só que o pedido saiu; quem confirma é um State recebido
            # depois da resposta, recente e conectado.
            w = self._wait(lambda s: self._fresh_state(s, answered) and s['state'].mode == mode,
                           min(deadline, time.monotonic() + 2.0), should_stop)
            if w == 'stop':
                return 'stop'
            if w == '':
                return ''
            if time.monotonic() >= deadline:
                return 'timeout'

    def takeoff(self, z: float, timeout_s: float, should_stop=Never) -> GotoResult:
        """GUIDED, arma (insistindo só em recusas transitórias) e sobe até z em map.

        O CommandTOL leva altitude relativa à home do ArduCopter; o adaptador passa
        z - origem_z, o que só vale se a home e a origem do EKF estão no ponto de
        partida, como neste laboratório. Por isso exige estar no chão, perto da origem.
        """
        if bad_timeout(timeout_s):
            return GotoResult(GotoStatus.REJECTED, detail=bad_timeout(timeout_s))
        s = self.sample()
        why = self._link_problem(s)
        if why:
            return GotoResult(GotoStatus.REJECTED, detail=why)
        here = self._pos(s)
        lo, hi = self.fence
        if not (math.isfinite(z) and lo[2] <= z <= hi[2]):
            return GotoResult(GotoStatus.REJECTED, detail=f'altura de decolagem inválida: {z}')
        if (abs(here[2] - self.origin[2]) > 1.0 or s['state'].armed
                or math.dist(here[:2], self.origin[:2]) > 1.0):
            return GotoResult(GotoStatus.REJECTED,
                              detail='decolagem só a partir do chão, desarmado, a até 1 m da origem')
        if z - here[2] < 1.0:
            return GotoResult(GotoStatus.REJECTED, detail=f'alvo {z:.1f} m não está acima do UAV')
        deadline = time.monotonic() + timeout_s
        why = self.set_mode('GUIDED', deadline, should_stop)
        if why == 'recusado':
            return GotoResult(GotoStatus.REJECTED, detail='modo GUIDED recusado')
        if why:
            return GotoResult(self._status(why), detail=f'modo GUIDED não confirmado ({why})')
        attempts, silent, t_guided, last_refusal = 0, 0, time.monotonic(), ''
        while True:
            attempts += 1
            r, why = self._call(self._arm, CommandBool.Request(value=True), deadline, should_stop)
            if why:
                return GotoResult(self._status(why), detail=f'arm sem resposta ({why}); '
                                  f'último aviso: {self.last_text() or "nenhum"}')
            if r.success:
                answered = time.monotonic()
                w = self._wait(lambda s: self._fresh_state(s, answered) and s['state'].armed,
                               min(deadline, time.monotonic() + 3.0), should_stop)
                if w == '':
                    break
                if w == 'stop':
                    return GotoResult(GotoStatus.ABORTED, detail='parada pedida')
                continue                                   # aceito mas não armou: pede de novo
            time.sleep(0.5)                                # o PreArm chega logo depois da recusa
            refused = self.last_text(since=self.sent_at)   # só avisos deste pedido
            last_refusal = refused or last_refusal
            if refused and not transient(refused):
                return GotoResult(GotoStatus.REJECTED, detail=f'arm recusado: {refused}')
            silent = 0 if refused else silent + 1
            if silent >= MAX_SILENT_REFUSALS:
                return GotoResult(GotoStatus.REJECTED,
                                  detail=f'arm recusado {silent} vezes sem PreArm do autopiloto')
            w = self._wait(lambda s: False, min(deadline, time.monotonic() + 1.5), should_stop)
            if w == 'stop':
                return GotoResult(GotoStatus.ABORTED, detail='parada pedida')
            if time.monotonic() >= deadline:
                return GotoResult(GotoStatus.TIMEOUT, detail=f'não armou em {timeout_s:.0f} s: '
                                  f'{refused or "sem motivo do autopiloto"}')
        t_arm = time.monotonic() - t_guided
        u = self.to_local(0.0, 0.0, z)[2]
        r, why = self._call(self._tko, CommandTOL.Request(altitude=float(u)), deadline,
                            should_stop)
        if why:
            return GotoResult(self._status(why), detail=f'decolagem sem resposta ({why})')
        if not r.success:
            return GotoResult(GotoStatus.REJECTED, detail=f'decolagem recusada (result {r.result})')
        res = self._until(lambda p: abs(p[2] - z), deadline, timeout_s, should_stop, hold=False)
        if res.ok:
            res.detail = (f'armou na tentativa {attempts}, {t_arm:.1f} s depois do GUIDED'
                          + (f'; última recusa: {last_refusal}' if last_refusal else ''))
        return res

    def _until(self, dist, deadline, timeout_s, should_stop, hold=True, publish=None):
        """Um passo = uma amostra. Precedência: parada, prazo, telemetria/modo, chegada.

        Ao chegar, o alvo já publicado continua valendo (o ArduCopter segura o ponto);
        em qualquer outro desfecho, `hold` manda a posição atual, se for seguro."""
        res = None
        try:
            res = self._step_until(dist, deadline, timeout_s, should_stop, publish)
            return res
        finally:
            if hold and (res is None or res.status is not GotoStatus.REACHED):
                self.hold()

    def _step_until(self, dist, deadline, timeout_s, should_stop, publish):
        while True:
            s = self.sample()
            p = self._pos(s)
            d = dist(p) if all(math.isfinite(c) for c in p) else math.nan
            if should_stop():
                return GotoResult(GotoStatus.ABORTED, d, 'parada pedida')
            if time.monotonic() >= deadline:
                return GotoResult(GotoStatus.TIMEOUT, d, f'{timeout_s:.1f} s sem chegar')
            why = self._flying_problem(s)
            if why:
                return GotoResult(GotoStatus.ABORTED, d, f'no voo: {why}')
            if d <= self.tol:
                return GotoResult(GotoStatus.REACHED, d)
            if publish:
                publish()
            time.sleep(self.period)

    def _setpoint(self, x, y, z):
        e, n, u = self.to_local(x, y, z)
        msg = PoseStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = e, n, u
        msg.pose.orientation.w = 1.0                 # yaw 0 em ENU: nariz para leste
        self._sp.publish(msg)

    def _inside(self, p) -> bool:
        lo, hi = self.fence
        return all(lo[i] <= p[i] <= hi[i] for i in range(3))

    def goto(self, x, y, z, timeout_s, should_stop=Never) -> GotoResult:
        if bad_timeout(timeout_s):
            return GotoResult(GotoStatus.REJECTED, detail=bad_timeout(timeout_s))
        if not all(math.isfinite(v) for v in (x, y, z)):
            return GotoResult(GotoStatus.REJECTED, detail='coordenada não finita')
        if not self._inside((x, y, z)):
            return GotoResult(GotoStatus.REJECTED, detail=f'({x:.1f}, {y:.1f}, {z:.1f}) fora da cerca')
        why = self._flying_problem(self.sample())
        if why:
            return GotoResult(GotoStatus.REJECTED, detail=f'veículo não está pronto para ir: {why}')
        target = (x, y, z)
        return self._until(lambda p: math.dist(p, target), time.monotonic() + timeout_s,
                           timeout_s, should_stop, publish=lambda: self._setpoint(*target))

    def hold(self) -> None:
        """Em GUIDED, o ArduCopter segura o último alvo: mandamos a posição atual,
        só se a telemetria está fresca e o veículo está armado em GUIDED."""
        s = self.sample()
        if not self._flying_problem(s):
            self._setpoint(*self._pos(s))

    def land(self, timeout_s, should_stop=Never) -> GotoResult:
        if bad_timeout(timeout_s):
            return GotoResult(GotoStatus.REJECTED, detail=bad_timeout(timeout_s))
        deadline = time.monotonic() + timeout_s
        why = self.set_mode('LAND', deadline, should_stop)
        if why == 'recusado':
            return GotoResult(GotoStatus.REJECTED, detail='modo LAND recusado')
        if why:
            return GotoResult(self._status(why), detail=f'modo LAND não confirmado ({why})')

        def landed(s):
            # O ArduCopter desarma sozinho ao detectar o pouso. Exige estado e pose
            # frescos, desarmado e perto do chão; o ExtendedState, se fresco, também
            # precisa dizer ON_GROUND (nesta configuração ele não chegou).
            if self._link_problem(s) or s['state'].armed:
                return False
            if not abs(self._pos(s)[2] - self.origin[2]) <= self.tol:   # NaN não pousa
                return False
            fresh_ext = s['ext'] is not None and s['ext_age'] <= self.state_max_age
            return not fresh_ext or s['ext'].landed_state == ON_GROUND
        w = self._wait(landed, deadline, should_stop)
        s = self.sample()
        z = self._pos(s)[2] - self.origin[2]
        if w == 'stop':
            return GotoResult(GotoStatus.ABORTED, z, 'parada pedida')
        if w == 'timeout':
            st, ext = s['state'], s['ext']
            return GotoResult(GotoStatus.TIMEOUT, z,
                              f'{timeout_s:.1f} s sem tocar o chão (armado={st.armed if st else "?"}, '
                              f'landed_state={ext.landed_state if ext else "nenhum"}; '
                              f'{self._link_problem(s) or "telemetria ok"})')
        return GotoResult(GotoStatus.REACHED, z, 'no chão e desarmado')

    def hover(self, seconds: float, should_stop=Never) -> GotoResult:
        """Paira onde está por `seconds`, vigiando a telemetria (laboratório do cap. 19).
        REACHED ao fim do tempo; ABORTED se a telemetria ou o modo se perderem."""
        if bad_timeout(seconds):
            return GotoResult(GotoStatus.REJECTED, detail=bad_timeout(seconds))
        end = time.monotonic() + seconds
        while True:
            s = self.sample()
            if should_stop():
                return GotoResult(GotoStatus.ABORTED, detail='parada pedida')
            why = self._flying_problem(s)          # a telemetria vem antes do fim do tempo
            if why:
                return GotoResult(GotoStatus.ABORTED, detail=f'no voo: {why}')
            if time.monotonic() >= end:
                return GotoResult(GotoStatus.REACHED, 0.0, f'pairou {seconds:.0f} s')
            time.sleep(self.period)
