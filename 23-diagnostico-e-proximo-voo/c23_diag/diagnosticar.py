"""O grafo visto de fora (cap. 23): quem publica, quem assina, se os contratos
combinam e o que de fato passa no tópico.

    ros2 run c23_diag diagnosticar <tópico> [--segundos 3]

Para cada par publicador x assinante, usa a mesma regra de compatibilidade de
QoS do ROS 2 (rclpy.qos.qos_check_compatible); um par que a regra não consegue
decidir (política desconhecida ou padrão do sistema) sai como inconclusivo.
Depois escuta o tópico como uma testemunha com BEST_EFFORT/VOLATILE, que é
compatível com qualquer publicador e conta só o tráfego novo (nada retido), e
mede a taxa (fila de 10: num tópico muito rápido, com o processo atrasado,
a contagem pode ficar abaixo do real). Só compara pares do mesmo tipo e da
mesma definição (hash do tipo, quando os dois lados o informam; hash
indisponível deixa a definição como não conferida, sem acusar nada). Sai com 1
se há par incompatível, tipos ou definições diferentes no tópico,
nenhum publicador ou nenhuma mensagem na janela. Um par incompatível não quer
dizer que os outros pares do tópico não funcionem.
"""
import argparse
import math
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, LivelinessPolicy, QoSCompatibility, QoSProfile, \
    ReliabilityPolicy, qos_check_compatible
from rosidl_runtime_py.utilities import get_message

# Aceita qualquer publicador e não recebe amostras retidas (TRANSIENT_LOCAL).
WITNESS = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT,
                     durability=DurabilityPolicy.VOLATILE,
                     liveliness=LivelinessPolicy.AUTOMATIC)


def short(q) -> str:
    return f'{q.reliability.name}/{q.durability.name}'


def full(e) -> str:
    return f'{e.node_namespace.rstrip("/")}/{e.node_name}'


def known_hash(e):
    """O hash da definição do tipo, ou None se a ponta não o informa (INVALID)."""
    h = getattr(e, 'topic_type_hash', None)
    if h is None or getattr(h, 'version', 0) < 0:
        return None
    text = str(h)
    return text if text and text != 'INVALID' else None


def same_type(p, s) -> bool:
    """Mesmo nome e, se os dois hashes são conhecidos, mesma definição."""
    hp, hs = known_hash(p), known_hash(s)
    return p.topic_type == s.topic_type and (hp is None or hs is None or hp == hs)


def pairs(pubs, subs) -> tuple:
    """([(pub, sub, motivo)] incompatíveis, [(pub, sub, motivo)] inconclusivos),
    só entre pontas do mesmo tipo e da mesma definição."""
    bad, unsure = [], []
    for p in pubs:
        for s in subs:
            if not same_type(p, s):
                continue
            level, why = qos_check_compatible(p.qos_profile, s.qos_profile)
            if level == QoSCompatibility.ERROR:
                bad.append((p, s, why.strip()))
            elif level == QoSCompatibility.WARNING:
                unsure.append((p, s, why.strip()))
    return bad, unsure


def type_problem(pubs, subs):
    """(problema ou None, nota de definição não conferida ou None)."""
    ends = list(pubs) + list(subs)
    names = sorted({e.topic_type for e in ends})
    if len(names) > 1:
        return f'tipos diferentes no mesmo tópico: {", ".join(names)}', None
    hashes = {known_hash(e) for e in ends}
    unknown = sum(1 for e in ends if known_hash(e) is None)
    if len(hashes - {None}) > 1:
        return f'{names[0]} com definições diferentes (hash do tipo) no mesmo tópico', None
    if unknown and len(ends) > 1:
        return None, f'definição do tipo não conferida: hash indisponível em {unknown} ponta(s)'
    return None, None


def seconds(text: str) -> float:
    value = float(text)
    if not math.isfinite(value) or value <= 0:
        raise argparse.ArgumentTypeError('precisa ser um número finito maior que zero')
    return value


def parse(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('topico')
    ap.add_argument('--segundos', type=seconds, default=3.0)
    return ap.parse_args(argv)


def main(argv=None) -> int:
    a = parse(argv)
    rclpy.init()
    node = Node('diagnostico')
    try:
        time.sleep(1.0)                                 # descoberta
        pubs = node.get_publishers_info_by_topic(a.topico)
        subs = [s for s in node.get_subscriptions_info_by_topic(a.topico)
                if full(s) != '/diagnostico']
        print(f'{a.topico}: {len(pubs)} publicador(es), {len(subs)} assinante(s)')
        for e in pubs:
            print(f'  pub  {full(e)}: {short(e.qos_profile)}')
        for e in subs:
            print(f'  sub  {full(e)}: {short(e.qos_profile)}')
        problems = []
        bad, unsure = pairs(pubs, subs)
        for p, s, why in bad:
            problems.append(f'{full(p)} -> {full(s)} incompatível: {why}')
        for p, s, why in unsure:
            print(f'INCONCLUSIVO: {full(p)} -> {full(s)}: {why}')
        mixed, note = type_problem(pubs, subs)
        if mixed:
            problems.append(mixed)
        if note:
            print(f'INCONCLUSIVO: {note}')
        if not pubs:
            problems.append('ninguém publica neste tópico')
        elif not mixed:
            count = [0]
            node.create_subscription(get_message(pubs[0].topic_type), a.topico,
                                     lambda _m: count.__setitem__(0, count[0] + 1), WITNESS)
            t0 = time.monotonic()
            while time.monotonic() - t0 < a.segundos:
                rclpy.spin_once(node, timeout_sec=0.1)
            print(f'  testemunha ({short(WITNESS)}): {count[0]} mensagens em '
                  f'{a.segundos:g} s ({count[0] / a.segundos:.1f} Hz)')
            if count[0] == 0:
                problems.append(f'a testemunha não recebeu nada em {a.segundos:g} s '
                                '(publicador parado, descoberta lenta ou tópico sem tráfego)')
        for x in problems:
            print(f'PROBLEMA: {x}')
        if problems:
            print('diagnóstico: veja acima')
        elif unsure or note:
            print('diagnóstico: sem incompatibilidade, com itens inconclusivos (veja acima)')
        else:
            print('diagnóstico: sem problema no contrato')
        return 1 if problems else 0
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    sys.exit(main())
