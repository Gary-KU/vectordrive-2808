"""Offline H7 reference codec. No bus access. Currents in integer mA."""
import struct

NODES = (1, 2, 3, 5, 6, 7)
COMMAND_ID = 0x092
FAST = 0x740

def pack_group(sequence, currents):
    """Missing node = SKIP (no refresh). Include an explicit zero to request zero."""
    if type(sequence) is not int or not 0 <= sequence < 32768:
        raise ValueError("15-bit sequence required")
    mask = 0
    for node, value in currents.items():
        if type(node) is not int or node not in NODES:
            raise ValueError("invalid node")
        if type(value) is not int or abs(value) > (2500 if node in (3, 7) else 2300):
            raise ValueError("invalid current mA")
        mask |= 1 << (node - 1)
    return COMMAND_ID, struct.pack("<4sHBx6h", b"GDC1", sequence, mask,
                                   *(currents.get(i, 0) for i in NODES))

def unpack_feedback(identifier, data):
    if identifier-FAST not in NODES or len(data) != 8 or data[7] & 128:
        raise ValueError("expected FD FAST")
    x = int.from_bytes(data[:5], "little")
    velocity = (((x >> 12) & 32767) ^ 16384) - 16384
    return dict(node=identifier-FAST, raw12=x & 4095,
                rad_s=None if velocity == -16384 else velocity * 0.02,
                iq_ma=((x >> 27) ^ 4096) - 4096,
                sequence=data[5], echo=data[6] & 127 if data[6] & 128 else None,
                flags=data[7])
