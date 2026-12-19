import os

import pytest

from pluto_dashboard_adapter.websocket import OP_TEXT, accept_key, encode_frame, read_frame


def test_accept_key_rfc6455_example():
    assert accept_key('dGhlIHNhbXBsZSBub25jZQ==') == 's3pPLMBiTxaQ9kYGzzhZRbK+xOo='


def masked(payload, opcode=OP_TEXT):
    head = bytearray(encode_frame(payload, opcode))
    n = len(payload)
    hl = 2 if n < 126 else 4 if n < 65536 else 10
    head[1] |= 0x80
    mask = os.urandom(4)
    return bytes(head[:hl]) + mask + bytes(b ^ mask[i % 4] for i, b in enumerate(payload))


@pytest.mark.parametrize('n', [0, 5, 125, 126, 65535, 65536, 200000])
def test_frames_round_trip_at_every_length_boundary(n):
    data = os.urandom(n)
    buf = bytearray(masked(data))

    def recv_exact(k):
        out = bytes(buf[:k])
        del buf[:k]
        return out

    op, payload = read_frame(recv_exact)
    assert op == OP_TEXT and payload == data and not buf
