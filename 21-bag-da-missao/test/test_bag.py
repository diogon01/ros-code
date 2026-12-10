"""Cap. 21: a conferência do bag, contra bags montados no teste (sem simulador)."""
import os
import shutil

import pytest
from rclpy.serialization import serialize_message
import rosbag2_py
from action_msgs.msg import GoalStatus, GoalStatusArray
import cv2
import numpy as np
from std_msgs.msg import String
from uav_interfaces.msg import CaptureEvent

from c21_bag.conferir import check
from c21_bag.gravacao import record_cmd

TOPICS = ['/uav1/mavros/state', '/uav1/capture_event']
ACTIONS = ['/execute_sector_scan']


def make_bag(tmp_path, images, with_state=True, with_action=True, stamps=None,
             final=GoalStatus.STATUS_SUCCEEDED):
    """Bag mcap com estado (String, basta para contar), ação e eventos de captura."""
    uri = str(tmp_path / 'bag')
    w = rosbag2_py.SequentialWriter()
    w.open(rosbag2_py.StorageOptions(uri=uri, storage_id='mcap'),
           rosbag2_py.ConverterOptions('', ''))
    topics = [('/uav1/capture_event', 'uav_interfaces/msg/CaptureEvent')]
    if with_state:
        topics.append(('/uav1/mavros/state', 'std_msgs/msg/String'))
    if with_action:
        topics.append(('/execute_sector_scan/_action/feedback', 'std_msgs/msg/String'))
        topics.append(('/execute_sector_scan/_action/status', 'action_msgs/msg/GoalStatusArray'))
    for i, (name, typ) in enumerate(topics):
        w.create_topic(rosbag2_py.TopicMetadata(id=i, name=name, type=typ,
                                                serialization_format='cdr'))
    t = 10**9
    for name, typ in topics:
        if typ == 'std_msgs/msg/String':
            w.write(name, serialize_message(String(data='x')), t)
        if typ.endswith('GoalStatusArray'):
            for k, s in enumerate((GoalStatus.STATUS_EXECUTING, final)):
                st = GoalStatus(status=s)
                st.goal_info.goal_id.uuid = [7] * 16
                w.write(name, serialize_message(GoalStatusArray(status_list=[st])), t + k)
    for k, path in enumerate(images):
        ev = CaptureEvent(image_id=f'img{k}', image_path=str(path))
        s = (stamps or [k + 1 for k in range(len(images))])[k]
        ev.header.stamp.sec = s
        w.write('/uav1/capture_event', serialize_message(ev), t + k)
    del w                                         # fecha: grava o metadata.yaml
    return uri


def images(tmp_path, n):
    out = []
    for k in range(n):
        p = tmp_path / f'img{k}.jpg'
        ok, jpg = cv2.imencode('.jpg', np.full((8, 8, 3), 40 * k, np.uint8))
        p.write_bytes(jpg.tobytes())
        out.append(p)
    return out


def test_record_cmd_puts_topics_after_flag():
    cmd = record_cmd('/tmp/x', ['/a', '/b'])
    assert cmd[cmd.index('--topics') + 1:] == ['/a', '/b']
    assert {'-s', 'mcap', 'zstd_fast', '--use-sim-time'} <= set(cmd)
    assert '--include-hidden-topics' not in cmd


def test_hidden_topics_need_the_flag_and_the_shipped_list_uses_no_actions():
    import os
    from c21_bag.gravacao import load
    here = os.path.dirname(__file__)
    topics, actions = load(os.path.join(here, '..', 'config', 'gravacao.yaml'))
    assert actions == []                          # rosbag2 0.33.4: --actions corta a descoberta
    assert '/execute_sector_scan/_action/status' in topics
    assert '--include-hidden-topics' in record_cmd('/tmp/x', topics)


def test_good_bag_passes(tmp_path):
    uri = make_bag(tmp_path, images(tmp_path, 3))
    ok, lines = check(uri, TOPICS, ACTIONS, exact=3)
    assert ok, lines
    assert 'capturas: 3, imagens inteiras: 3' in '\n'.join(lines)


def test_unclosed_bag_is_caught(tmp_path):
    uri = make_bag(tmp_path, images(tmp_path, 1))
    os.remove(os.path.join(uri, 'metadata.yaml'))   # o que sobra de um kill -9
    ok, lines = check(uri, TOPICS, ACTIONS)
    assert not ok and 'sem metadata.yaml' in lines[0]


@pytest.mark.parametrize('case', ['sem_topico', 'sem_acao', 'sem_arquivo', 'poucas',
                                  'demais', 'fora_de_ordem', 'cortada', 'repetida',
                                  'falsa', 'sem_fim'])
def test_each_problem_is_named(tmp_path, case):
    imgs = images(tmp_path, 2)
    kw = {}
    if case == 'sem_topico':
        kw['with_state'] = False
    if case == 'sem_acao':
        kw['with_action'] = False
    if case == 'fora_de_ordem':
        kw['stamps'] = [5, 3]
    uri = make_bag(tmp_path, imgs, **kw)
    if case == 'sem_arquivo':
        imgs[1].unlink()
    if case == 'cortada':                         # JPEG sem o marcador de fim
        imgs[1].write_bytes(imgs[1].read_bytes()[:-2])
    if case == 'falsa':                           # marcadores certos, conteúdo que não decodifica
        imgs[1].write_bytes(b'\xff\xd8\xff\xe0 jpeg de mentira \xff\xd9')
    if case == 'sem_fim':                         # a meta nunca terminou no bag
        uri = make_bag(tmp_path / 's', imgs, final=GoalStatus.STATUS_EXECUTING)
    if case == 'repetida':
        uri = make_bag(tmp_path / 'r', [imgs[0], imgs[0]])
    exact = {'poucas': 3, 'demais': 1}.get(case)
    ok, lines = check(uri, TOPICS, ACTIONS, exact)
    text = '\n'.join(lines)
    assert not ok
    expected = {'sem_topico': 'sem mensagens em /uav1/mavros/state',
                'sem_acao': 'sem mensagens da ação /execute_sector_scan',
                'sem_arquivo': 'captura(s) sem imagem inteira',
                'poucas': '2 capturas, esperava 3',
                'demais': '2 capturas, esperava 1',
                'cortada': 'captura(s) sem imagem inteira',
                'repetida': 'id ou arquivo repetido',
                'falsa': 'captura(s) sem imagem inteira',
                'sem_fim': 'sem estado final',
                'fora_de_ordem': 'fora de ordem'}[case]
    assert expected in text, text


def test_metadata_must_match_what_is_read(tmp_path):
    uri = make_bag(tmp_path, images(tmp_path, 2))
    meta = os.path.join(uri, 'metadata.yaml')
    text = open(meta).read()
    # o reindex reescreve o metadata.yaml; aqui, um que mente na contagem
    assert 'message_count: 2' in text
    open(meta, 'w').write(text.replace('message_count: 2', 'message_count: 7', 1))
    ok, lines = check(uri, TOPICS, ACTIONS)
    assert not ok and any('metadata.yaml diz 7' in x for x in lines), lines


def test_goal_seen_only_in_feedback_needs_an_end(tmp_path):
    from uav_interfaces.action import ExecuteSectorScan
    FB = ExecuteSectorScan.Impl.FeedbackMessage
    uri = str(tmp_path / 'bag')
    w = rosbag2_py.SequentialWriter()
    w.open(rosbag2_py.StorageOptions(uri=uri, storage_id='mcap'),
           rosbag2_py.ConverterOptions('', ''))
    names = [('/execute_sector_scan/_action/status', 'action_msgs/msg/GoalStatusArray'),
             ('/execute_sector_scan/_action/feedback',
              'uav_interfaces/action/ExecuteSectorScan_FeedbackMessage')]
    for i, (n, ty) in enumerate(names):
        w.create_topic(rosbag2_py.TopicMetadata(id=i, name=n, type=ty, serialization_format='cdr'))
    done = GoalStatus(status=GoalStatus.STATUS_SUCCEEDED)
    done.goal_info.goal_id.uuid = [1] * 16
    w.write(names[0][0], serialize_message(GoalStatusArray(status_list=[done])), 10)
    fb = FB()
    fb.goal_id.uuid = [2] * 16                    # outra meta, sem status nenhum
    w.write(names[1][0], serialize_message(fb), 11)
    del w
    ok, lines = check(uri, [], ACTIONS)
    assert not ok and any('sem estado final' in x for x in lines), lines


def test_exact_captures_without_the_topic_is_a_problem(tmp_path):
    uri = make_bag(tmp_path, images(tmp_path, 1))
    ok, lines = check(uri, ['/uav1/mavros/state'], ACTIONS, exact=6)
    assert not ok and any('não grava' in x for x in lines), lines
