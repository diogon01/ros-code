"""Cap. 4: o nó encerra limpo tanto com Ctrl+C (SIGINT) quanto com SIGTERM."""
import signal
import subprocess
import sys
import time

import pytest


@pytest.mark.parametrize('sig', [signal.SIGINT, signal.SIGTERM])
def test_clean_exit(sig):
    proc = subprocess.Popen(
        [sys.executable, '-m', 'c04_state.uav_state'],
        stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    time.sleep(2.0)                      # tempo de o nó entrar no spin
    proc.send_signal(sig)
    out, _ = proc.communicate(timeout=10)
    assert proc.returncode == 0, out
    assert 'Traceback' not in out, out
