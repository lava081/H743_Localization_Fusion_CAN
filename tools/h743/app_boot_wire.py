"""Bounded app-to-boot maintenance handshake, standard protobuf v3 envelope.

Uses the canonical BOOT_ENTER_REQ/ACK messages (kinds249/250). No serial open,
termios changes, device reset or sleeps here: callers must own the transport.
The separate Bootloader protocol starts only after the matching app ACK.
"""
import secrets
import struct
import time


def crc32c(data):
    value = 0xffffffff
    for byte in data:
        value ^= byte
        for _ in range(8):
            value = (value >> 1) ^ (0x82f63b78 if value & 1 else 0)
    return value ^ 0xffffffff


def cobs_encode(data):
    out = bytearray(b'\0')
    at, code = 0, 1
    for byte in data:
        if not byte:
            out[at] = code
            at, code = len(out), 1
            out.append(0)
        else:
            out.append(byte)
            code += 1
            if code == 255:
                out[at] = code
                at, code = len(out), 1
                out.append(0)
    out[at] = code
    return bytes(out) + b'\0'


def decode_frame(encoded):
    if not encoded or len(encoded) > 773:
        raise ValueError('app frame length')
    out, at = bytearray(), 0
    while at < len(encoded):
        code = encoded[at]
        at += 1
        if not code or at + code - 1 > len(encoded):
            raise ValueError('app COBS')
        chunk = encoded[at:at + code - 1]
        if 0 in chunk:
            raise ValueError('app COBS zero')
        out.extend(chunk)
        at += code - 1
        if code < 255 and at < len(encoded):
            out.append(0)
        if len(out) > 768:
            raise ValueError('app raw capacity')
    if len(out) < 26 or out[0] != 3:
        raise ValueError('app envelope')
    kind = out[1]
    header = 22 if kind in (240, 241, 242, 243, 244, 245, 246, 248, 249, 250) else 30
    if len(out) < header + 4 or crc32c(out[:-4]) != struct.unpack('<I', out[-4:])[0]:
        raise ValueError('app CRC')
    return kind, bytes(out[2:18]), struct.unpack('<I', out[18:22])[0], bytes(out[header:-4])


def _varint(data, at):
    start, value = at, 0
    for shift in range(0, 70, 7):
        if at == len(data):
            raise ValueError('truncated protobuf')
        byte = data[at]
        at += 1
        if shift == 63 and byte > 1:
            raise ValueError('protobuf overflow')
        value |= (byte & 127) << shift
        if byte < 128:
            if at - start > 1 and byte == 0:
                raise ValueError('noncanonical protobuf')
            return value, at
    raise ValueError('protobuf varint')


def fields(payload, specification):
    result, at = {}, 0
    while at < len(payload):
        key, at = _varint(payload, at)
        number, wire = key >> 3, key & 7
        if number not in specification or number in result or specification[number] != wire:
            raise ValueError('unexpected protobuf field')
        value, at = _varint(payload, at)
        if wire == 2:
            if value > len(payload) - at:
                raise ValueError('truncated protobuf bytes')
            value, at = payload[at:at + value], at + value
        elif wire != 0:
            raise ValueError('unsupported protobuf field')
        result[number] = value
    if result.keys() != specification.keys():
        raise ValueError('missing protobuf field')
    return result


def request_frame(boot, nonce, sequence=1):
    if len(boot) != 16 or not any(boot) or len(nonce) != 16 or not any(nonce) or not 0 < sequence <= 0xffffffff:
        raise ValueError('invalid boot request identity')
    raw = struct.pack('<BB16sI', 3, 249, boot, sequence) + b'\x0a\x10' + nonce
    # An explicit delimiter reanchors a receiver returning from clock/DMA
    # discontinuity before its first and only maintenance request.
    return b'\0' + cobs_encode(raw + struct.pack('<I', crc32c(raw)))


def enter_bootloader(transport, timeout_s=3.0, expected_baud=460800):
    """transport.read(deadline)->bytes, write_all(bytes,deadline)->None.

    This bounded exchange sends exactly one request. Queue admission, serial
    write completion and arbitrary reboot noise are never treated as an ACK.
    """
    if not 0 < timeout_s <= 30:
        raise ValueError('app handshake timeout')
    deadline = time.monotonic() + timeout_s
    encoded, discard, boot, nonce = bytearray(), False, None, None
    while time.monotonic() < deadline:
        for byte in transport.read(deadline):
            if byte:
                if len(encoded) >= 773:
                    encoded.clear()
                    discard = True
                elif not discard:
                    encoded.append(byte)
                continue
            if discard:
                encoded.clear()
                discard = False
                continue
            packet = bytes(encoded)
            encoded.clear()
            try:
                kind, identity, sequence, payload = decode_frame(packet)
                if boot is None and kind == 1:
                    hello = fields(payload, {1: 0, 2: 2, 3: 2, 4: 0, 5: 0, 6: 0, 7: 0, 8: 0})
                    if hello[1] != 1 or not any(identity) or len(hello[2]) != 12 or not 1 <= len(hello[3]) <= 63 or hello[4] != expected_baud:
                        continue
                    boot, nonce = identity, secrets.token_bytes(16)
                    transport.write_all(request_frame(boot, nonce), deadline)
                elif boot is not None and kind == 250 and identity == boot and sequence == 1:
                    ack = fields(payload, {1: 2, 2: 0})
                    if ack[1] == nonce and ack[2] == 0:
                        return {'boot_nonce': boot.hex(), 'request_nonce': nonce.hex(), 'acknowledged': True}
            except (ValueError, struct.error):
                continue
    raise TimeoutError('no matching application boot-entry acknowledgement')
