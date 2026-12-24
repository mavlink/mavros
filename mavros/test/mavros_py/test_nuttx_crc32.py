# -*- coding: utf-8 -*-

import pytest

from mavros.nuttx_crc32 import nuttx_crc32


def reference(data: bytes, crc: int = 0) -> int:
    """CRC-32 as NuttX does it: reflected 0x04C11DB7, no inversion in or out."""
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = (crc >> 1) ^ (0xEDB88320 if crc & 1 else 0)
    return crc


@pytest.mark.parametrize(
    "data",
    [b"", b"\0", b"a", b"123456789", bytes(range(256)), b"mavros" * 1000],
)
def test_nuttx_crc32(data):
    assert nuttx_crc32(data) == reference(data)
    assert nuttx_crc32(bytearray(data)) == reference(data)


def test_known_value():
    # CRC-32/JAMCRC of "123456789" with zero initial value
    assert nuttx_crc32(b"123456789") == 0x2DFD2D88


def test_nuttx_crc32_continues():
    data = bytes(range(256)) * 10

    crc = 0
    for start in range(0, len(data), 239):
        end = start + 239
        crc = nuttx_crc32(data[start:end], crc)

    assert crc == nuttx_crc32(data)
