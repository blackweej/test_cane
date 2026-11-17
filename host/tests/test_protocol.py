"""변환 규칙(§9 머리말)과 프로토콜 규칙(I15, §9.3 펌웨어 규칙)."""
import struct

import pytest

from cane_log import ble, uart
from cane_log.conv import Saturation, f32, f32_mul, round_half_away, scale_round_sat


def test_round_half_away_not_bankers():
    assert [round_half_away(x) for x in (0.5, 1.5, 2.5, -0.5, -2.5)] == [1, 2, 3, -1, -3]
    assert round(2.5) == 2  # 그래서 round()를 쓰지 않는다
    # floor(|x| + 0.5)는 여기서 1이 된다(덧셈 반올림). lroundf는 0
    assert round_half_away(0.49999999999999994) == 0 and round_half_away(-0.49999999999999994) == 0


def test_f32_mul_matches_float32():
    np = pytest.importorskip("numpy")
    for a, s in ((157.8, 10.0), (1.21, 100.0), (0.1, 3.0), (87.5, 10.0), (359.95, 10.0)):
        assert f32_mul(a, s) == float(np.float32(a) * np.float32(s))


def test_saturation_counts_and_clamps():
    sat = Saturation()
    assert scale_round_sat(400.0, 10.0, 0, 3599, sat) == 3599
    assert scale_round_sat(-1.0, 10.0, 0, 3599, sat) == 0
    assert sat.count == 2


def test_nav_input_firmware_rules():
    b = bytearray(ble.encode_nav_input(10.0, 5, 9, 20.0, 1.0, 3, 2, 1))
    assert ble.decode_nav_input(bytes(b)).nav_state == 0          # 모르는 nav_state → 0
    struct.pack_into("<H", b, 0, 3600)
    assert ble.decode_nav_input(bytes(b)).theta_target_x10 is None  # 범위 밖 → 무효
    with pytest.raises(ble.DecodeError):
        ble.decode_nav_input(bytes(b[:11]))


def test_f3_result_failed_status_fields_cleared():
    b = ble.encode_f3_result(5, 1, -1, 1, 2, 4, 3)
    assert b == bytes([5, 1, 0, 0, 0x80, 0, 3])
    bad = bytes([5, 1, 0xFF, 0, 0x80, 0, 3])
    with pytest.raises(ble.DecodeError):
        ble.decode_f3_result(bad)


def test_i15_result_encoder_drops_steps_when_not_ok():
    steps = [uart.Step(1700, 280, 45, 0)]
    p = uart.encode_result(13, 1, 0, 0, 0, 2, steps)
    assert p[3] == 0 and len(p) == uart.RESULT_HEADER_LEN


def test_i15_result_decoder_rejects_steps_when_not_ok():
    ok = uart.encode_result(13, 0, 1, 0, 0, 2, [uart.Step(1700, 280, 45, 0)])
    forged = bytes([ok[0], 1]) + ok[2:]
    with pytest.raises(uart.FrameError):
        uart.decode_result(forged)


def test_uart_frame_crc_and_length():
    f = uart.encode_ping(7)
    assert uart.decode_frame(f) == (uart.T_PING, 7, b"")
    with pytest.raises(uart.FrameError):
        uart.decode_frame(f[:-1] + bytes([f[-1] ^ 1]))
    with pytest.raises(ValueError):
        uart.encode_frame(0x10, 0, bytes(257))


def test_f32_roundtrip():
    assert f32(0.1) != 0.1 and f32(f32(0.1)) == f32(0.1)
