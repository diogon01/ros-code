"""Confere o bag de uma missão (cap. 21).

    ros2 run c21_bag conferir <pasta_do_bag> [--lista gravacao.yaml] [--capturas N]

Um bag "prova" a missão só se (1) fechou direito (tem metadata.yaml), (2) tem
mensagens em cada tópico e ação da lista, contadas LENDO o bag inteiro (e o
metadata.yaml precisa bater com a leitura), e (3) cada evento de captura tem
id e arquivo próprios, e o arquivo é uma imagem inteira (JPEG com início e fim,
ou PNG) que o OpenCV decodifica. Com --capturas N, exige exatamente N. Sai com 0 se tudo vale; com 1,
dizendo o que falhou. Se a lista tem o status de uma action, cada meta
precisa terminar no bag (SUCCEEDED, CANCELED ou ABORTED).

Limites: o metadata.yaml de um bag reindexado também passa no item (1); a
conferência não diz se as fotos mostram o alvo.
"""
import argparse
import os
import sys

from ament_index_python.packages import get_package_share_directory
from rclpy.serialization import deserialize_message
from action_msgs.msg import GoalStatus, GoalStatusArray
import cv2
import rosbag2_py
from rosidl_runtime_py.utilities import get_message
from uav_interfaces.msg import CaptureEvent

from c21_bag.gravacao import load

CAPTURE = '/uav1/capture_event'
TERMINAL = {GoalStatus.STATUS_SUCCEEDED: 'SUCCEEDED', GoalStatus.STATUS_CANCELED: 'CANCELED',
            GoalStatus.STATUS_ABORTED: 'ABORTED'}


def read_all(bag: str, capture: str = CAPTURE, statuses=()) -> tuple:
    """Lê o bag inteiro: ({tópico: lidas}, [(carimbo ns, id, arquivo)], {meta: último estado})."""
    rd = rosbag2_py.SequentialReader()
    rd.open(rosbag2_py.StorageOptions(uri=bag, storage_id=''),
            rosbag2_py.ConverterOptions('', ''))
    counts, evs, goals = {}, [], {}
    types = {t.name: t.type for t in rd.get_all_topics_and_types()}
    feedback = {n: get_message(types[n]) for n in types
                if any(n == s[:-len('status')] + 'feedback' for s in statuses)}
    while rd.has_next():
        name, data, _t = rd.read_next()
        counts[name] = counts.get(name, 0) + 1
        if name == capture:
            ev = deserialize_message(data, CaptureEvent)
            evs.append((ev.header.stamp.sec * 10**9 + ev.header.stamp.nanosec,
                        ev.image_id, ev.image_path))
        elif name in statuses:
            for st in deserialize_message(data, GoalStatusArray).status_list:
                goals[bytes(st.goal_info.goal_id.uuid)] = st.status
        elif name in feedback:                    # meta que só aparece no feedback também conta
            fb = deserialize_message(data, feedback[name])
            if hasattr(fb, 'goal_id'):
                goals.setdefault(bytes(fb.goal_id.uuid), None)
    return counts, evs, goals


def whole_image(path: str) -> bool:
    """JPEG com marcador de início e de fim (ou PNG com IEND) que o OpenCV decodifica."""
    try:
        with open(path, 'rb') as f:
            data = f.read()
    except OSError:
        return False
    if data[:3] == b'\xff\xd8\xff':
        ends = data.rstrip(b'\x00')[-2:] == b'\xff\xd9'
    else:
        ends = data[:8] == b'\x89PNG\r\n\x1a\n' and b'IEND' in data[-12:]
    return ends and cv2.imread(path) is not None


def check(bag: str, topics, actions, exact=None) -> tuple:
    """(ok, linhas do relatório)."""
    if not os.path.isfile(os.path.join(bag, 'metadata.yaml')):
        return False, [f'bag não fechado: {bag} sem metadata.yaml '
                       '(o gravador morreu sem fechar o arquivo?)']
    meta = rosbag2_py.Info().read_metadata(bag, '')
    listed = {t.topic_metadata.name: t.message_count for t in meta.topics_with_message_count}
    try:
        statuses = [a + '/_action/status' for a in actions] + \
            [t for t in topics if t.endswith('/_action/status')]
        counts, evs, goals = read_all(bag, statuses=statuses)
    except Exception as err:                      # noqa: BLE001  arquivo ilegível
        return False, [f'bag ilegível: {bag}: {err}']
    lines = [f'{bag}: {meta.storage_identifier}, '
             f'{meta.duration.nanoseconds / 1e9:.1f} s, {sum(counts.values())} mensagens lidas']
    problems = [f'metadata.yaml diz {listed.get(name, 0)} em {name}, li {counts.get(name, 0)}'
                for name in sorted(set(listed) | set(counts))
                if listed.get(name, 0) != counts.get(name, 0)]
    for t in topics:
        n = counts.get(t, 0)
        lines.append(f'  {t}: {n}')
        if n == 0:
            problems.append(f'sem mensagens em {t}')
    for a in actions:
        n = sum(c for name, c in counts.items() if name.startswith(a + '/_action/'))
        lines.append(f'  {a} (ação): {n}')
        if n == 0:
            problems.append(f'sem mensagens da ação {a}')
    if statuses:
        ends = [TERMINAL.get(s, f'não terminal ({s})') for s in goals.values()]
        lines.append(f'  metas: {len(goals)}, último estado: {", ".join(ends) or "nenhum"}')
        if not goals or any(s not in TERMINAL for s in goals.values()):
            problems.append('meta da varredura sem estado final no bag')
    if exact is not None and CAPTURE not in topics:
        problems.append(f'--capturas pedido, mas a lista não grava {CAPTURE}')
    if CAPTURE in topics:
        bad = [p for _s, _i, p in evs if not whole_image(p)]
        stamps = [s for s, _i, _p in evs]
        lines.append(f'  capturas: {len(evs)}, imagens inteiras: {len(evs) - len(bad)}')
        if exact is not None and len(evs) != exact:
            problems.append(f'{len(evs)} capturas, esperava {exact}')
        if exact is None and not evs:
            problems.append('nenhuma captura')
        if bad:
            problems.append(f'{len(bad)} captura(s) sem imagem inteira, ex.: {bad[0]}')
        if len({i for _s, i, _p in evs}) < len(evs) or len({p for _s, _i, p in evs}) < len(evs):
            problems.append('capturas com id ou arquivo repetido')
        if any(b <= a for a, b in zip(stamps, stamps[1:])):
            problems.append('instantes de captura fora de ordem')
    lines += [f'PROBLEMA: {p}' for p in problems]
    lines.append('bag conferido' if not problems else 'bag NÃO confere')
    return not problems, lines


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('bag')
    ap.add_argument('--lista', default=os.path.join(
        get_package_share_directory('c21_bag'), 'config', 'gravacao.yaml'))
    ap.add_argument('--capturas', type=int, default=None, help='número exato esperado')
    a = ap.parse_args(argv)
    topics, actions = load(a.lista)
    ok, lines = check(a.bag, topics, actions, a.capturas)
    print('\n'.join(lines))
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
