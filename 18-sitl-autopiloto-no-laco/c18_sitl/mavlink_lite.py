"""Leitor MAVLink mínimo, sem dependências (cap. 18).

Não é o MAVROS nem o pymavlink: é o suficiente para ver o que o SITL manda
pela porta TCP. Separa quadros MAVLink 1 (0xFE) e 2 (0xFD), confere o CRC dos
três tipos que decodifica e só conta os demais. Um quadro v2 com flag de
incompatibilidade desconhecida é descartado (só o bit de assinatura é
entendido); a assinatura é pulada, não verificada: este leitor não autentica.
Depois de lixo, a ressincronização procura o próximo 0xFD/0xFE, que pode ser um
byte interno; como só três IDs têm CRC conferido, um falso início pode engolir
quadros válidos até o leitor se reencontrar. Para observar, basta; para
controlar um veículo, use o MAVROS.
Só o MAVLink 2 corta zeros do fim do payload; num v1 curto, o decodificador
recusa.

Referência do formato: https://mavlink.io/en/guide/serialization.html
"""
import struct
from dataclasses import dataclass, field

# msgid -> (nome, CRC_EXTRA) dos que decodificamos (common.xml do MAVLink)
KNOWN = {0: ('HEARTBEAT', 50), 2: ('SYSTEM_TIME', 137), 253: ('STATUSTEXT', 83)}
# custom_mode do ArduCopter -> nome (só os que o livro usa)
COPTER_MODES = {0: 'STABILIZE', 3: 'AUTO', 4: 'GUIDED', 5: 'LOITER', 6: 'RTL', 9: 'LAND'}
MAV_MODE_FLAG_SAFETY_ARMED = 128
INCOMPAT_SIGNED = 0x01


def x25(data: bytes, crc: int = 0xFFFF) -> int:
    """CRC-16/MCRF4XX, o 'X.25' do MAVLink."""
    for b in data:
        tmp = b ^ (crc & 0xFF)
        tmp = (tmp ^ (tmp << 4)) & 0xFF
        crc = ((crc >> 8) ^ (tmp << 8) ^ (tmp << 3) ^ (tmp >> 4)) & 0xFFFF
    return crc


@dataclass
class Frame:
    version: int
    sysid: int
    compid: int
    msgid: int
    payload: bytes
    crc_ok: object = None        # True/False para os conhecidos; None se não conferido


@dataclass
class Parser:
    buf: bytearray = field(default_factory=bytearray)
    bad_crc: int = 0
    dropped: int = 0              # quadros v2 com flag incompatível desconhecida

    def feed(self, data: bytes) -> list:
        self.buf += data
        out = []
        while True:
            i = next((k for k, b in enumerate(self.buf) if b in (0xFD, 0xFE)), None)
            if i is None:
                self.buf.clear()
                return out
            del self.buf[:i]
            v2 = self.buf[0] == 0xFD
            hdr = 10 if v2 else 6
            if len(self.buf) < hdr:
                return out
            if v2 and self.buf[2] & ~INCOMPAT_SIGNED:
                self.dropped += 1
                del self.buf[:1]                  # não sabemos o tamanho: ressincroniza
                continue
            plen = self.buf[1]
            sig = 13 if v2 and (self.buf[2] & INCOMPAT_SIGNED) else 0
            total = hdr + plen + 2 + sig
            if len(self.buf) < total:
                return out
            raw = bytes(self.buf[:total])
            del self.buf[:total]
            if v2:
                sysid, compid = raw[5], raw[6]
                msgid = raw[7] | raw[8] << 8 | raw[9] << 16
            else:
                sysid, compid, msgid = raw[3], raw[4], raw[5]
            payload = raw[hdr:hdr + plen]
            crc_ok = None
            if msgid in KNOWN:
                crc = x25(raw[1:hdr + plen])
                crc = x25(bytes([KNOWN[msgid][1]]), crc)
                crc_ok = crc == struct.unpack_from('<H', raw, hdr + plen)[0]
                self.bad_crc += not crc_ok
            out.append(Frame(2 if v2 else 1, sysid, compid, msgid, payload, crc_ok))


def _pad(payload: bytes, size: int, version: int = 2) -> bytes:
    """MAVLink 2 corta zeros do fim do payload; devolvemos ao tamanho cheio."""
    if len(payload) > size or (version == 1 and len(payload) != size):
        raise ValueError(f'payload de {len(payload)} bytes; esperado {size} (v{version})')
    return payload + bytes(size - len(payload))


def heartbeat(payload: bytes, version: int = 2) -> dict:
    custom_mode, mav_type, autopilot, base_mode, status, _ver = struct.unpack(
        '<IBBBBB', _pad(payload, 9, version))
    return {'custom_mode': custom_mode, 'type': mav_type, 'autopilot': autopilot,
            'armed': bool(base_mode & MAV_MODE_FLAG_SAFETY_ARMED), 'system_status': status,
            'mode': COPTER_MODES.get(custom_mode, str(custom_mode))}


def system_time(payload: bytes, version: int = 2) -> dict:
    unix_us, boot_ms = struct.unpack('<QI', _pad(payload, 12, version))
    return {'time_unix_usec': unix_us, 'time_boot_ms': boot_ms}


def statustext(payload: bytes, version: int = 2) -> dict:
    p = _pad(payload, 51 if version == 1 else 54, version)   # v2 traz id e chunk_seq
    return {'severity': p[0], 'text': p[1:51].split(b'\0', 1)[0].decode('ascii', 'replace')}


def build(msgid: int, payload: bytes, sysid=1, compid=1, seq=0, version=2, incompat=0) -> bytes:
    """Monta um quadro MAVLink 1 ou 2, sem assinatura (para os testes)."""
    if version == 1:
        hdr = bytes([0xFE, len(payload), seq, sysid, compid, msgid])
    else:
        hdr = bytes([0xFD, len(payload), incompat, 0, seq, sysid, compid,
                     msgid & 0xFF, (msgid >> 8) & 0xFF, (msgid >> 16) & 0xFF])
    crc = x25(hdr[1:] + payload)
    crc = x25(bytes([KNOWN[msgid][1]]), crc)
    return hdr + payload + struct.pack('<H', crc)
