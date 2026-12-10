"""Cap. 5: o contrato de QoS executado. Cada teste é um par publicador/assinante."""
import time

import rclpy
from rclpy.event_handler import SubscriptionEventCallbacks
from rclpy.executors import SingleThreadedExecutor
from std_msgs.msg import Float64

from rclpy.qos import QoSPolicyKind, QoSProfile, ReliabilityPolicy

from c05_qos.profiles import IMAGE, LATCHED, SENSOR

# Diferem SÓ na confiabilidade: o teste isola uma política.
BE_ONLY = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
RELIABLE_ONLY = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)


def _spin(executor, until, seconds):
    deadline = time.monotonic() + seconds
    while not until() and time.monotonic() < deadline:
        executor.spin_once(timeout_sec=0.05)


def _pair(pub_qos, sub_qos, late, publish_every=None, seconds=2.0):
    """Publica 6.0; o assinante nasce depois (late) ou antes. Devolve o que chegou."""
    rclpy.init()
    try:
        node = rclpy.create_node('qos_pair')
        ex = SingleThreadedExecutor()
        ex.add_node(node)
        got, incompatible = [], []
        events = SubscriptionEventCallbacks(
            incompatible_qos=lambda info: incompatible.append(info))

        def subscribe():
            node.create_subscription(Float64, 'wind_mps',
                                     lambda m: got.append(m.data), sub_qos,
                                     event_callbacks=events)

        if not late:
            subscribe()
        pub = node.create_publisher(Float64, 'wind_mps', pub_qos)
        if publish_every:
            node.create_timer(publish_every, lambda: pub.publish(Float64(data=6.0)))
        else:
            _spin(ex, lambda: False, 0.5)       # descoberta antes do anúncio
            pub.publish(Float64(data=6.0))
        if late:
            _spin(ex, lambda: False, 0.5)
            subscribe()
        _spin(ex, lambda: bool(got), seconds)
        return got, incompatible
    finally:
        rclpy.shutdown()


def test_latched_late_joiner_gets_last_value():
    got, _ = _pair(LATCHED, LATCHED, late=True)
    assert got == [6.0]


def test_volatile_late_joiner_gets_nothing_and_no_warning():
    got, incompatible = _pair(LATCHED, SENSOR, late=True)
    assert got == [] and incompatible == []


def test_best_effort_publisher_vs_reliable_subscriber_is_incompatible():
    got, incompatible = _pair(BE_ONLY, RELIABLE_ONLY, late=False, publish_every=0.1)
    assert got == []
    assert incompatible, 'o evento de QoS incompatível deveria disparar'
    assert incompatible[-1].last_policy_kind == QoSPolicyKind.RELIABILITY


def test_reliable_publisher_serves_best_effort_subscriber():
    got, _ = _pair(IMAGE, SENSOR, late=False, publish_every=0.1)
    assert got and got[0] == 6.0
