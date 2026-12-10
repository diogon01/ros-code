"""Testes do cap. 4: a regra de descarga e o nó publicando de verdade."""
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.executors import SingleThreadedExecutor
from sensor_msgs.msg import BatteryState

from c04_state.uav_state import UavState, drain


def test_drain_never_goes_negative():
    assert drain(1.0) < 1.0
    assert drain(0.0005) == 0.0
    assert drain(1.0, ticks=2000) == 0.0


def test_node_publishes_battery_and_pose():
    rclpy.init()
    try:
        node = UavState()
        probe = rclpy.create_node('probe')
        got = {}
        probe.create_subscription(
            BatteryState, 'battery', lambda m: got.setdefault('battery', m), 10)
        probe.create_subscription(
            PoseStamped, 'pose', lambda m: got.setdefault('pose', m), 10)
        executor = SingleThreadedExecutor()
        executor.add_node(node)
        executor.add_node(probe)
        deadline = time.monotonic() + 10.0
        while len(got) < 2 and time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.1)
        assert 0.0 < got['battery'].percentage < 1.0
        assert got['pose'].header.frame_id == 'map'
        assert got['pose'].pose.position.z == 10.0
    finally:
        rclpy.shutdown()
