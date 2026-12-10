"""Sonda MAVLink do SITL (cap. 18): conecta na porta TCP e conta o que chega.

    ros2 run c18_sitl mav_probe [--port 5760] [--seconds 20]

Imprime os HEARTBEATs que mudam (modo, armado, estado), os STATUSTEXT (é onde
aparecem os "PreArm: ..."), quantos quadros de cada tipo e a razão entre o
relógio do autopiloto (SYSTEM_TIME.time_boot_ms) e o da parede. Em lock-step,
essa razão é o fator de tempo real da simulação.

Atenção: o SITL só começa a rodar quando alguém conecta na serial 0. Esta
sonda é esse alguém; sem ela (ou sem o MAVROS, no cap. 19), ele espera.

Sai com 0 se recebeu HEARTBEAT do ArduPilot; com 1 se não.
"""
import argparse
import collections
import socket
import sys
import time

from c18_sitl.mavlink_lite import KNOWN, Parser, heartbeat, statustext, system_time

MAV_AUTOPILOT_ARDUPILOTMEGA = 3


def probe(host: str, port: int, seconds: float, out=print) -> int:
    try:
        sock = socket.create_connection((host, port), timeout=3.0)
    except OSError as err:
        out(f'sem conexão em {host}:{port}: {err}')
        return 1
    sock.settimeout(0.5)
    parser, counts = Parser(), collections.Counter()
    t0 = time.monotonic()
    st = {'first_boot': None, 'last_boot': None, 'last_hb': None}

    def show(f, now):
        if f.msgid == 0:
            hb = heartbeat(f.payload, f.version)
            key = (hb['mode'], hb['armed'], hb['system_status'], hb['autopilot'])
            if key != st['last_hb']:
                out(f'{now:5.1f} s  HEARTBEAT sys {f.sysid}: modo {hb["mode"]}, '
                    f'{"armado" if hb["armed"] else "desarmado"}, '
                    f'estado {hb["system_status"]}, autopiloto {hb["autopilot"]}, tipo {hb["type"]}')
                st['last_hb'] = key
        elif f.msgid == 2:
            boot = system_time(f.payload, f.version)['time_boot_ms'] / 1000.0
            if st['first_boot'] is None:
                st['first_boot'] = (now, boot)
            st['last_boot'] = (now, boot)
        elif f.msgid == 253:
            out(f'{now:5.1f} s  STATUSTEXT: {statustext(f.payload, f.version)["text"]}')

    try:
        while time.monotonic() - t0 < seconds:
            try:
                data = sock.recv(4096)
            except socket.timeout:
                continue
            if not data:
                out(f'{time.monotonic() - t0:5.1f} s  conexão fechada pelo SITL')
                break
            for f in parser.feed(data):
                counts[KNOWN.get(f.msgid, (f'msgid {f.msgid}',))[0]] += 1
                if f.crc_ok is not True:          # só decodifica o que o CRC confirmou
                    continue
                now = time.monotonic() - t0
                try:
                    show(f, now)
                except ValueError as err:          # tamanho de payload impossível
                    out(f'{now:5.1f} s  msgid {f.msgid} inválido: {err}')
    finally:
        sock.close()
    top = ', '.join(f'{n} {k}' for k, n in counts.most_common(6))
    extra = f'; descartados: {parser.dropped}' if parser.dropped else ''
    out(f'quadros: {sum(counts.values())} ({top}); CRC ruim: {parser.bad_crc}{extra}')
    fb, lb = st['first_boot'], st['last_boot']
    if fb and lb and lb[0] > fb[0]:
        out(f'relógio do autopiloto / parede: {(lb[1] - fb[1]) / (lb[0] - fb[0]):.2f}')
    ok = st['last_hb'] is not None and st['last_hb'][3] == MAV_AUTOPILOT_ARDUPILOTMEGA
    if not ok:
        out('nenhum HEARTBEAT do ArduPilot')
    return 0 if ok else 1


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('--host', default='127.0.0.1')
    ap.add_argument('--port', type=int, default=5760)
    ap.add_argument('--seconds', type=float, default=20.0)
    a = ap.parse_args(argv)
    if not a.seconds > 0:
        print('--seconds precisa ser positivo', file=sys.stderr)
        return 2
    return probe(a.host, a.port, a.seconds, out=lambda s: print(s, flush=True))


if __name__ == '__main__':
    sys.exit(main())
