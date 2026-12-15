"""Frozen UDP v1 vectors C1-C4, T1 and X1 (section 4.4)."""

import pytest

from protocol.packet import ProtocolError, decode_packet, encode_packet
from protocol.vectors import VECTORS, get


@pytest.mark.parametrize("vector", [v for v in VECTORS if v.valid],
                         ids=[v.vector_id for v in VECTORS if v.valid])
def test_valid_vectors_decode_and_reencode_byte_for_byte(vector):
    packet = decode_packet(vector.data())
    for field, expected in vector.expected.items():
        assert getattr(packet, field) == expected, field
    assert encode_packet(packet).hex() == vector.hex


@pytest.mark.parametrize("vector", [v for v in VECTORS if not v.valid],
                         ids=[v.vector_id for v in VECTORS if not v.valid])
def test_invalid_vectors_are_rejected(vector):
    with pytest.raises(ProtocolError):
        decode_packet(vector.data())


def test_vector_ids_are_unique_and_cover_every_kind():
    ids = [vector.vector_id for vector in VECTORS]
    assert len(ids) == len(set(ids))
    assert {"C1", "C2", "C3", "C4", "T1", "X1"} == set(ids)
    assert get("T1").expected["rover_state"] == 2


def test_every_valid_vector_is_28_bytes():
    for vector in VECTORS:
        assert len(vector.data()) == 28


def test_truncated_and_extended_vectors_are_rejected():
    data = get("C1").data()
    with pytest.raises(ProtocolError):
        decode_packet(data[:-1])
    with pytest.raises(ProtocolError):
        decode_packet(data + b"\x00")
