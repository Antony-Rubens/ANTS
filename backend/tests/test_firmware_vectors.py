"""ESP32 test-vector header tests (section 4.4)."""

from protocol.firmware_vectors import emit_c_header, write_header
from protocol.vectors import VECTORS


def test_header_holds_every_vector_once():
    header = emit_c_header()
    assert "#define ANTS_TEST_VECTOR_COUNT 6" in header
    assert "#define ANTS_TEST_VECTOR_LENGTH 28" in header
    for vector in VECTORS:
        assert f'{{"{vector.vector_id}"' in header
        first_byte = f"0x{vector.data()[0]:02x}"
        assert first_byte in header


def test_header_keeps_the_valid_and_reject_split():
    header = emit_c_header()
    lines = [line for line in header.splitlines() if '"C1"' in line]
    assert lines and lines[0].rstrip().endswith("1},")
    bad = [line for line in header.splitlines() if '"X1"' in line]
    assert bad and bad[0].rstrip().endswith("0},")


def test_header_is_plain_c_with_one_guard():
    header = emit_c_header()
    assert header.count("#ifndef ANTS_TEST_VECTORS_H") == 1
    assert header.count("#endif") == 1
    assert "static const ants_test_vector_t ANTS_TEST_VECTORS[]" in header


def test_written_header_matches_the_generator(tmp_path):
    path = write_header(tmp_path / "test_vectors.h")
    with open(path, encoding="utf-8") as handle:
        assert handle.read() == emit_c_header()
