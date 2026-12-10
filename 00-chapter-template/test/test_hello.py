"""Testes do modelo: uma regra pura e um teste de grafo real (rclpy em processo).

Rodam com `colcon test` (pytest) e também sem pytest: `python3 test/test_hello.py`.
"""
import time

import rclpy
from rclpy.executors import SingleThreadedExecutor
from std_msgs.msg import String

from c00_chapter_template.hello_node import HelloNode, status_text


def test_status_text_is_deterministic():
    assert status_text(1) == "uav1 alive #1"
    assert status_text(42) == "uav1 alive #42"


def test_node_publishes_on_status_topic():
    rclpy.init()
    try:
        talker = HelloNode()
        listener = rclpy.create_node("listener")
        received = []
        listener.create_subscription(String, "status", lambda m: received.append(m.data), 10)
        executor = SingleThreadedExecutor()
        executor.add_node(talker)
        executor.add_node(listener)
        deadline = time.monotonic() + 10.0
        while not received and time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.1)
        assert received, "nenhuma mensagem em /status em 10 s"
        assert received[0].startswith("uav1 alive #")
        talker.destroy_node()
        listener.destroy_node()
    finally:
        rclpy.shutdown()


if __name__ == "__main__":
    import sys
    failures = 0
    for name, fn in sorted(globals().items()):
        if name.startswith("test_") and callable(fn):
            try:
                fn()
                print(f"PASS {name}")
            except AssertionError as exc:
                failures += 1
                print(f"FAIL {name}: {exc}")
    sys.exit(1 if failures else 0)
