"""Cap. 7: o servidor, que não tem timer, também encerra limpo com SIGINT e SIGTERM.

Com o padrão antigo (rclpy.spin + SIGTERM tratado em Python), este nó travava:
sem timer, o executor nunca acordava para o Python atender o sinal.
"""
import signal
import subprocess
import sys
import time

import pytest


@pytest.mark.parametrize('sig', [signal.SIGINT, signal.SIGTERM])
def test_clean_exit_without_timer(sig):
    proc = subprocess.Popen(
        [sys.executable, '-m', 'c07_services.goto_server'],
        stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    time.sleep(2.0)
    proc.send_signal(sig)
    out, _ = proc.communicate(timeout=10)
    assert proc.returncode == 0, out
    assert 'Traceback' not in out, out
