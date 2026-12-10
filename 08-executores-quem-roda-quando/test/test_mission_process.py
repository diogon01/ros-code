"""Cap. 8: a missão como processo, parada no meio de um ponto e servidor mudo."""
import signal
import subprocess
import sys
import threading
import time

import pytest


def _start(module, ns, *params):
    """Sobe o processo e junta a saída numa lista, linha a linha, numa thread."""
    cmd = [sys.executable, '-u', '-m', module, '--ros-args', '-r', f'__ns:={ns}']
    for p in params:
        cmd += ['-p', p]
    proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    proc.lines = []
    proc.reader = threading.Thread(target=lambda: proc.lines.extend(proc.stdout), daemon=True)
    proc.reader.start()
    return proc


def _wait_for(proc, text, timeout):
    """Espera `text` aparecer na saída (em vez de um sleep cego)."""
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if any(text in ln for ln in list(proc.lines)):
            return True
        time.sleep(0.05)
    return False


def _stop(proc, timeout=10):
    proc.send_signal(signal.SIGINT)
    proc.wait(timeout=timeout)
    proc.reader.join(timeout=2)
    return proc.returncode, ''.join(proc.lines)


@pytest.mark.parametrize('mode', ['mt', 'async', 'thread'])
def test_stop_during_a_point(mode):
    ns = f'/teste_c08_{mode}'
    server = _start('c07_services.goto_server', ns, 'delay_s:=2.0')
    mission = _start('c08_executors.mission', ns, f'mode:={mode}')
    assert _wait_for(mission, '-> chegou', 15.0), ''.join(mission.lines)
    time.sleep(0.5)                       # o 2º ponto já está em curso (servidor leva 2 s)
    t0 = time.monotonic()
    code, out = _stop(mission)
    elapsed = time.monotonic() - t0
    _stop(server)
    assert code == 0, out
    assert 'Traceback' not in out and 'never retrieved' not in out and '[ERROR]' not in out, out
    assert out.count('-> chegou') >= 2 and '-> travado' not in out, out   # o ponto em curso terminou
    assert elapsed < CALL_LIMIT_S, out    # termina o ponto em curso e sai


def test_async_without_answer_times_out():
    ns = '/teste_c08_mudo'
    server = _start('c07_services.goto_server', ns, 'delay_s:=30.0')
    mission = _start('c08_executors.mission', ns, 'mode:=async')
    assert _wait_for(mission, '-> travado', 15.0), ''.join(mission.lines)  # prazo de 3 s venceu
    t0 = time.monotonic()
    code, out = _stop(mission)
    elapsed = time.monotonic() - t0
    server.kill()
    server.communicate()
    assert code == 0, out
    assert '-> travado' in out, out
    assert 'Traceback' not in out and 'never retrieved' not in out and '[ERROR]' not in out, out
    assert elapsed < CALL_LIMIT_S, out


CALL_LIMIT_S = 4.0   # prazo da chamada (3 s) + folga
