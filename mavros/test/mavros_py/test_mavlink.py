# -*- coding: utf-8 -*-

import struct

import pytest
from builtin_interfaces.msg import Time
from mavros_msgs.msg import Mavlink

pytest.importorskip("pymavlink")

from pymavlink.dialects.v10 import common as mav10  # noqa: E402
from pymavlink.dialects.v20 import common as mav20  # noqa: E402

from mavros.mavlink import (  # noqa: E402
    convert_to_bytes,
    convert_to_payload64,
    convert_to_rosmsg,
)


def packed(dialect, encode, *args):
    """Make a message of the dialect, give it with its wire bytes."""
    mav = dialect.MAVLink(None, srcSystem=1, srcComponent=240)
    mav.seq = 42
    msg = getattr(mav, encode)(*args)
    return msg, bytes(msg.pack(mav))


# payload of 9 bytes: more than one octet of payload64, the last one is not full
HEARTBEAT = ("heartbeat_encode", 6, 8, 0xC0, 0x12345678, 4, 3)
# payload of 28 bytes
ATTITUDE = ("attitude_encode", 1000, 0.1, 0.2, 0.3, 0.01, 0.02, 0.03)
# trailing zero bytes of a v2 payload are not sent
COMMAND_ACK = ("command_ack_encode", 400, 0)


@pytest.mark.parametrize("message", [HEARTBEAT, ATTITUDE, COMMAND_ACK])
def test_v2_round_trip(monkeypatch, message):
    monkeypatch.setenv("MAVLINK20", "1")
    msg, wire = packed(mav20, *message)

    rosmsg = convert_to_rosmsg(msg)

    assert rosmsg.framing_status == Mavlink.FRAMING_OK
    assert rosmsg.magic == Mavlink.MAVLINK_V20
    assert (rosmsg.sysid, rosmsg.compid, rosmsg.seq) == (1, 240, 42)
    assert rosmsg.msgid == msg.get_msgId()
    assert rosmsg.len == len(msg.get_payload())
    assert len(rosmsg.payload64) == (rosmsg.len + 7) // 8
    assert rosmsg.checksum == msg.get_crc()
    assert bytes(convert_to_bytes(rosmsg)) == wire


@pytest.mark.parametrize("message", [HEARTBEAT, ATTITUDE])
def test_v1_round_trip(monkeypatch, message):
    monkeypatch.delenv("MAVLINK20", raising=False)
    msg, wire = packed(mav10, *message)

    rosmsg = convert_to_rosmsg(msg)

    assert rosmsg.magic == Mavlink.MAVLINK_V10
    assert (rosmsg.sysid, rosmsg.compid, rosmsg.seq) == (1, 240, 42)
    assert rosmsg.msgid == msg.get_msgId()
    assert rosmsg.len == len(msg.get_payload())
    assert bytes(convert_to_bytes(rosmsg)) == wire


def test_v2_message_id_takes_three_bytes():
    rosmsg = Mavlink(
        magic=Mavlink.MAVLINK_V20,
        len=8,
        seq=1,
        sysid=2,
        compid=3,
        msgid=0x010203,
        checksum=0xBEEF,
        payload64=[0x0807060504030201],
    )

    data = bytes(convert_to_bytes(rosmsg))

    assert data == bytes(
        [0xFD, 8, 0, 0, 1, 2, 3, 0x03, 0x02, 0x01, 1, 2, 3, 4, 5, 6, 7, 8, 0xEF, 0xBE]
    )


def test_signed_message_keeps_the_signature():
    rosmsg = Mavlink(
        magic=Mavlink.MAVLINK_V20,
        len=8,
        incompat_flags=1,
        payload64=[0],
        signature=list(range(13)),
    )

    data = bytes(convert_to_bytes(rosmsg))

    assert len(data) == 10 + 8 + 2 + 13
    assert data[2] == 1
    assert data[-13:] == bytes(range(13))


def test_stamp(monkeypatch):
    monkeypatch.setenv("MAVLINK20", "1")
    msg, _ = packed(mav20, *HEARTBEAT)

    assert convert_to_rosmsg(msg, Time(sec=5, nanosec=7)).header.stamp == Time(
        sec=5, nanosec=7
    )

    # the current time otherwise
    assert convert_to_rosmsg(msg).header.stamp.sec > 0


def test_signed_message_is_not_converted(monkeypatch):
    monkeypatch.setenv("MAVLINK20", "1")
    msg, _ = packed(mav20, *HEARTBEAT)
    monkeypatch.setattr(msg, "get_signed", lambda: True)

    with pytest.raises(ValueError, match="Signed message"):
        convert_to_rosmsg(msg)


def test_payload_shorter_than_its_length():
    rosmsg = Mavlink(magic=Mavlink.MAVLINK_V20, len=9, payload64=[0])

    with pytest.raises(ValueError, match="payload length is bigger"):
        convert_to_bytes(rosmsg)


@pytest.mark.parametrize(
    "payload, expected",
    [
        (b"", ()),
        (b"\x01", (1,)),
        (bytes(range(1, 9)), (0x0807060504030201,)),
        (bytes(range(1, 10)), (0x0807060504030201, 9)),
        (bytearray(b"\xff" * 16), (2**64 - 1, 2**64 - 1)),
    ],
)
def test_convert_to_payload64(payload, expected):
    payload64 = convert_to_payload64(payload)

    assert payload64 == expected
    assert struct.pack(f"<{len(expected)}Q", *payload64)[: len(payload)] == payload
