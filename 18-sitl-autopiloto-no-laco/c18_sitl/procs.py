"""Encerrar um launch inteiro nos testes (caps. 18 e 19).

O launch roda num grupo de processos próprio (start_new_session=True). Para
encerrar: SIGINT no grupo, que é o Ctrl+C; quem sobrar depois do prazo leva
SIGTERM e, por fim, SIGKILL. A escalada olha o grupo inteiro, não só o líder:
um líder que saiu deixando filhos não conta como encerramento limpo.
"""
import os
import signal
import subprocess
import time


def group_members(pgid: int) -> list:
    out = subprocess.run(['pgrep', '-g', str(pgid)], capture_output=True, text=True).stdout
    return [int(p) for p in out.split()]


def stop_group(proc: subprocess.Popen, grace=(40.0, 10.0, 5.0)):
    """Encerra o grupo de `proc`.

    Devolve (sobraram_ao_sigint, sobraram_no_fim): o primeiro vazio quer dizer
    encerramento limpo pelo Ctrl+C; o segundo vazio quer dizer que nada ficou
    vivo, nem depois do SIGKILL.
    """
    first = None
    for sig, wait in zip((signal.SIGINT, signal.SIGTERM, signal.SIGKILL), grace):
        try:
            os.killpg(proc.pid, sig)
        except ProcessLookupError:
            pass                                  # ninguém mais no grupo
        deadline = time.monotonic() + wait
        while time.monotonic() < deadline:
            if proc.poll() is not None and not group_members(proc.pid):
                break
            time.sleep(0.2)
        left = group_members(proc.pid)
        if first is None:
            first = left + ([proc.pid] if proc.poll() is None and proc.pid not in left else [])
        if proc.poll() is not None and not left:
            break
    try:
        proc.wait(timeout=5.0)
    except subprocess.TimeoutExpired:
        pass
    final = group_members(proc.pid) + ([proc.pid] if proc.poll() is None else [])
    return first or [], sorted(set(final))


def check_stopped(proc: subprocess.Popen) -> list:
    """Para usar no `finally`: encerra e, se algo sobreviveu até ao SIGKILL, falha ali
    mesmo (a exceção original, se houver, fica encadeada). Devolve os que sobraram ao
    SIGINT, para o teste conferir o encerramento limpo depois."""
    first, final = stop_group(proc)
    if final:
        raise AssertionError(f'processos do launch vivos até depois do SIGKILL: {final}')
    return first


def port_busy(tcp=(), udp=()) -> list:
    """Portas locais ocupadas, por protocolo (filtro do próprio ss, sem busca textual)."""
    busy = []
    for proto, flag, ports in (('tcp', '-Hltn', tcp), ('udp', '-Hlun', udp)):
        for port in ports:
            out = subprocess.run(['ss', flag, f'sport = :{port}'], capture_output=True,
                                 text=True).stdout
            if out.strip():
                busy.append(f'{proto}/{port}')
    return busy
