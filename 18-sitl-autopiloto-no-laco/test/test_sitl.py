"""Cap. 18: o leitor MAVLink, o mundo e o SITL no laço."""
import os
import shutil
import signal
import socket
import struct
import subprocess
import threading
import time

import pytest
from ament_index_python.packages import get_package_share_directory

from c18_sitl.mav_probe import probe
from c18_sitl.procs import check_stopped, port_busy, stop_group
from c18_sitl.mavlink_lite import Parser, build, heartbeat, statustext, x25
from c18_sitl.world import IMU_SYSTEM, build_sitl_world


def _hb(mode=4, armed=False):
    return build(0, struct.pack('<IBBBBB', mode, 2, 3, 128 if armed else 1, 4, 3))


def test_crc_matches_the_mavlink_check_value():
    assert x25(b'123456789') == 0x6F91          # CRC-16/MCRF4XX, valor de verificação


def test_parser_reassembles_split_frames_and_skips_noise():
    data = b'\x00lixo' + _hb() + build(253, bytes([4]) + b'PreArm: Need Position Estimate')
    p, frames = Parser(), []
    for i in range(0, len(data), 7):             # chega em pedaços, como pelo TCP
        frames += p.feed(data[i:i + 7])
    assert [f.msgid for f in frames] == [0, 253] and all(f.crc_ok for f in frames)
    assert heartbeat(frames[0].payload)['mode'] == 'GUIDED'
    assert statustext(frames[1].payload)['text'] == 'PreArm: Need Position Estimate'


def test_parser_counts_a_corrupted_frame():
    bad = bytearray(_hb())
    bad[12] ^= 0xFF                               # um byte do payload trocado
    p = Parser()
    assert p.feed(bytes(bad))[0].crc_ok is False and p.bad_crc == 1


# Vetores independentes: gerados com os cabeçalhos C oficiais do MAVLink que vêm com o
# MAVROS (/opt/ros/lyrical/include/mavlink/v2.0, mavlink_msg_*_pack_chan), não com build().
HB_V1 = bytes.fromhex('fe09000101000400000002038104039995')          # GUIDED, armado, v1
HB_V2 = bytes.fromhex('fd090000000101000000000000000203010303f447')  # STABILIZE, v2
ST_V2 = bytes.fromhex('fd1f0000010101fd00000250726541726d3a204e65656420506f736974696f6e'
                      '20457374696d617465df39')                     # STATUSTEXT truncado
ST_V1 = bytes.fromhex('fe33000101fd06' + '4172647550696c6f74205265616479' + '00' * 35 + '4760')


def test_parser_matches_official_mavlink_vectors():
    p = Parser()
    frames = p.feed(HB_V1 + HB_V2 + ST_V2)
    assert [(f.version, f.msgid, f.crc_ok) for f in frames] == [(1, 0, True), (2, 0, True),
                                                               (2, 253, True)]
    assert heartbeat(frames[0].payload, 1)['mode'] == 'GUIDED' and heartbeat(frames[0].payload, 1)['armed']
    assert heartbeat(frames[1].payload)['mode'] == 'STABILIZE'
    assert len(frames[2].payload) == 31            # o v2 cortou os zeros do fim (51 -> 31)
    assert statustext(frames[2].payload)['text'] == 'PreArm: Need Position Estimate'
    assert build(0, frames[1].payload) == HB_V2    # o nosso montador gera o mesmo quadro
    with pytest.raises(ValueError):                # v1 não trunca: payload curto é inválido
        heartbeat(frames[0].payload[:5], 1)
    st1 = Parser().feed(ST_V1)[0]                  # v1: 51 bytes, sem as extensões do v2
    assert (st1.version, st1.crc_ok, len(st1.payload)) == (1, True, 51)
    assert statustext(st1.payload, 1)['text'] == 'ArduPilot Ready'
    with pytest.raises(ValueError):
        statustext(st1.payload + bytes(3), 1)      # 54 bytes só existem no v2


def test_parser_drops_unknown_incompat_flags_and_resyncs():
    p = Parser()
    frames = p.feed(build(0, b'\x00' * 9, incompat=0x02) + _hb())
    assert p.dropped == 1 and [f.msgid for f in frames] == [0] and frames[0].crc_ok


def test_world_gets_imu_and_one_uav():
    worlds = os.path.join(get_package_share_directory('c13_world'), 'worlds')
    w = build_sitl_world(worlds)
    assert w.count(IMU_SYSTEM.strip()) == 1
    assert w.count('model://iris_with_gimbal') == 1 and '<name>uav1</name>' in w
    assert '<pose>-68 0 0.195 0 0 0</pose>' in w


def _serve(frames, port_holder):
    srv = socket.socket()
    srv.settimeout(5.0)                           # sem cliente em 5 s, o servidor desiste
    srv.bind(('127.0.0.1', 0))
    srv.listen(1)
    port_holder.append(srv.getsockname()[1])
    conn, _ = srv.accept()
    for f in frames:
        conn.sendall(f)
        time.sleep(0.05)
    time.sleep(0.3)
    conn.close()
    srv.close()


def test_probe_reports_heartbeats_and_statustext():
    port = []
    frames = [_hb(0), build(253, bytes([4]) + b'EKF3 IMU0 is using GPS'), _hb(4, armed=True)]
    t = threading.Thread(target=_serve, args=(frames, port), daemon=True)
    t.start()
    deadline = time.monotonic() + 5.0
    while not port:
        assert time.monotonic() < deadline, 'servidor falso não abriu a porta'
        time.sleep(0.01)
    lines = []
    assert probe('127.0.0.1', port[0], 3.0, out=lines.append) == 0
    text = '\n'.join(lines)
    assert 'modo STABILIZE, desarmado' in text and 'modo GUIDED, armado' in text
    assert 'STATUSTEXT: EKF3 IMU0 is using GPS' in text and 'CRC ruim: 0' in text


def test_probe_without_sitl_fails():
    s = socket.socket()
    s.bind(('127.0.0.1', 0))
    port = s.getsockname()[1]
    s.close()                                     # porta livre, ninguém escutando
    lines = []
    assert probe('127.0.0.1', port, 1.0, out=lines.append) == 1
    assert 'sem conexão' in lines[0]


def test_stop_group_catches_orphans_of_a_leader_that_left():
    # o líder sai na hora e deixa um filho no grupo, ignorando SIGINT e SIGTERM
    proc = subprocess.Popen(['bash', '-c', "trap '' INT TERM; (trap '' INT TERM; sleep 60) & exit 0"],
                            start_new_session=True)
    proc.wait(timeout=5.0)
    from c18_sitl.procs import group_members
    assert group_members(proc.pid)                 # o órfão continua no grupo
    first, final = stop_group(proc, grace=(1.0, 1.0, 3.0))
    assert first and final == [] and not group_members(proc.pid)


SITL = os.environ.get('SITL_BIN', os.path.expanduser('~/ardupilot_sitl/4.4.4/arducopter'))
APGZ = os.environ.get('ARDUPILOT_GAZEBO', os.path.expanduser('~/ardupilot_gazebo'))


# Critério de skip: binário do SITL, plugin compilado e `nvidia-smi` no PATH (o launch
# usa a GPU NVIDIA por padrão, como nos capítulos 13 a 16).
@pytest.mark.skipif(not (os.path.exists(SITL) and shutil.which('nvidia-smi')
                         and os.path.exists(os.path.join(APGZ, 'build', 'libArduPilotPlugin.so'))),
                    reason='sem SITL, ardupilot_gazebo ou nvidia-smi')
def test_sitl_in_the_loop(tmp_path):
    busy = port_busy(tcp=[5760], udp=[9002])
    if busy:
        pytest.skip(f'portas em uso (outro SITL/launch rodando): {busy}')
    env = dict(os.environ, GZ_PARTITION='teste_c18', ROS_DOMAIN_ID='52')
    launch = subprocess.Popen(['ros2', 'launch', 'c18_sitl', 'sitl.launch.py', f'sitl_bin:={SITL}',
                               f'ardupilot_gazebo:={APGZ}', f'run_dir:={tmp_path}'],
                              stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
                              start_new_session=True, env=env)
    log, waiting = [], threading.Event()

    def reader():
        for line in launch.stdout:
            log.append(line)
            if 'Waiting for connection' in line:
                waiting.set()
    th = threading.Thread(target=reader, daemon=True)
    th.start()
    survivors = None
    try:
        assert waiting.wait(60.0), 'SITL não abriu a 5760 em 60 s:\n' + ''.join(log[-40:])
        lines = []
        code = probe('127.0.0.1', 5760, 50.0, out=lines.append)
        text = '\n'.join(lines)
        assert code == 0, text
        assert 'autopiloto 3, tipo 2' in text and 'CRC ruim: 0' in text
        assert 'EKF3 IMU0 is using GPS' in text, text
        ratio = float(text.split('relógio do autopiloto / parede: ')[1].split()[0])
        assert 0.9 < ratio < 1.1                  # lock-step a tempo real
    finally:
        survivors = check_stopped(launch)         # sempre roda, mesmo se a sonda falhou
        th.join(timeout=5.0)
    assert survivors == [], f'sobraram ao Ctrl+C: {survivors}'
    assert launch.returncode == 0, ''.join(log)[-2000:]
