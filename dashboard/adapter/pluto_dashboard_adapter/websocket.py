"""Minimal RFC 6455 WebSocket for a server that pushes text frames (stdlib only, like hardware/web_camera.py).
The browser only ever sends close / ping frames to this endpoint."""
from __future__ import annotations

import base64
import hashlib
import struct

GUID = '258EAFA5-E914-47DA-95CA-C5AB0DC85B11'
OP_TEXT, OP_CLOSE, OP_PING, OP_PONG = 0x1, 0x8, 0x9, 0xA


def accept_key(client_key: str) -> str:
    return base64.b64encode(hashlib.sha1((client_key.strip() + GUID).encode()).digest()).decode()


def encode_frame(payload: bytes, opcode: int = OP_TEXT) -> bytes:
    n = len(payload)
    head = bytes([0x80 | opcode])
    if n < 126:
        head += bytes([n])
    elif n < 1 << 16:
        head += bytes([126]) + struct.pack('!H', n)
    else:
        head += bytes([127]) + struct.pack('!Q', n)
    return head + payload


def read_frame(recv_exact) -> tuple[int, bytes]:
    """Read one client frame with recv_exact(n) -> bytes. Returns (opcode, unmasked payload)."""
    b0, b1 = recv_exact(2)
    opcode, masked, n = b0 & 0x0F, b1 & 0x80, b1 & 0x7F
    if n == 126:
        n = struct.unpack('!H', recv_exact(2))[0]
    elif n == 127:
        n = struct.unpack('!Q', recv_exact(8))[0]
    if n > 1 << 20:
        raise ValueError('client frame too large')
    mask = recv_exact(4) if masked else b'\0\0\0\0'
    data = recv_exact(n)
    return opcode, bytes(c ^ mask[i % 4] for i, c in enumerate(data))
