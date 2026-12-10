"""Cap. 25: a regra dos pares, a testemunha e a linha de comando (sem grafo rodando)."""
from types import SimpleNamespace as NS

import pytest
from rclpy.qos import DurabilityPolicy, LivelinessPolicy, QoSProfile, ReliabilityPolicy, \
    qos_check_compatible

from rclpy.type_hash import TypeHash

from c25_diag.diagnosticar import WITNESS, pairs, parse, type_problem


AUTO = LivelinessPolicy.AUTOMATIC


def ep(name, rel, dur=DurabilityPolicy.VOLATILE, kind='geometry_msgs/msg/PoseStamped'):
    return NS(node_name=name, node_namespace='/', topic_type=kind, topic_type_hash='RIHS01_ok',
              qos_profile=QoSProfile(depth=5, reliability=rel, durability=dur,
                                     liveliness=AUTO))


BE, REL = ReliabilityPolicy.BEST_EFFORT, ReliabilityPolicy.RELIABLE


def test_reliable_subscriber_of_best_effort_publisher_is_flagged():
    bad, unsure = pairs([ep('publicador', BE)], [ep('registro', BE), ep('captura', REL)])
    assert [(p.node_name, s.node_name) for p, s, _ in bad] == [('publicador', 'captura')]
    assert 'Best effort publisher and reliable subscription' in bad[0][2]
    assert unsure == []


def test_compatible_graph_has_no_pairs():
    assert pairs([ep('publicador', REL)], [ep('a', BE), ep('b', REL)]) == ([], [])


def test_undecidable_pair_is_inconclusive_not_ok():
    bad, unsure = pairs([ep('p', ReliabilityPolicy.SYSTEM_DEFAULT)], [ep('s', REL)])
    assert bad == [] and len(unsure) == 1


def test_witness_accepts_every_publisher_and_gets_no_history():
    for rel in (BE, REL):
        for dur in (DurabilityPolicy.VOLATILE, DurabilityPolicy.TRANSIENT_LOCAL):
            pub = QoSProfile(depth=1, reliability=rel, durability=dur, liveliness=AUTO)
            assert qos_check_compatible(pub, WITNESS)[1] == ''
    assert WITNESS.durability == DurabilityPolicy.VOLATILE


def test_mixed_types_are_a_problem_and_not_paired():
    assert type_problem([ep('p', BE)], [ep('s', BE)]) == (None, None)
    other = ep('s', REL, kind='std_msgs/msg/String')
    assert 'tipos diferentes' in type_problem([ep('p', BE)], [other])[0]
    assert pairs([ep('p', BE)], [other]) == ([], [])


def test_same_name_different_definition_is_a_problem():
    a, b = ep('p', BE), ep('s', BE)
    a.topic_type_hash, b.topic_type_hash = 'RIHS01_aa', 'RIHS01_bb'
    assert 'definições diferentes' in type_problem([a], [b])[0]
    assert pairs([a], [b]) == ([], [])


def test_unavailable_hash_is_inconclusive_not_a_problem():
    a, b = ep('p', BE), ep('s', REL)
    a.topic_type_hash, b.topic_type_hash = 'RIHS01_aa', TypeHash()     # INVALID
    problem, note = type_problem([a], [b])
    assert problem is None and 'não conferida' in note
    assert len(pairs([a], [b])[0]) == 1          # o par de QoS continua sendo avaliado


@pytest.mark.parametrize('bad', ['0', '-1', 'inf', 'nan'])
def test_window_must_be_finite_and_positive(bad):
    with pytest.raises(SystemExit):
        parse(['/t', '--segundos', bad])
    assert parse(['/t', '--segundos', '0.5']).segundos == 0.5
