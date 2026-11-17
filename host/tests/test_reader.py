"""로그 리더 (명세 §10.1): CRC가 시각을 덮는지, 형식 버전 판별, 다시 맞추기."""
import json
import struct
from pathlib import Path

import pytest

from cane_log import kinds, reader

ROOT = Path(__file__).resolve().parents[2]
G = json.loads((ROOT / "contract" / "golden_vectors.json").read_text(encoding="utf-8"))
IMU_FRAME = bytes.fromhex(G["log"]["imu_record"]["hex"])


def cfg(fmt, t=0):
    return kinds.encode_record_frame(t, kinds.K_CFG, kinds.encode_cfg_head(9, 2, 0, fmt) + b"\x00\x00")


def test_golden_imu_frame_reads():
    st = reader.ReadStats()
    recs = list(reader.iter_records(IMU_FRAME, st))
    assert len(recs) == 1 and st.crc_errors == 0
    r = recs[0]
    assert r.t_us == 1_000_000 and r.name == "IMU"
    w, f, ts, fl = kinds.decode_imu_payload(r.payload)
    assert w == (10, -5, 3) and f == (100, -200, 16384) and ts == 0x12345 and fl == 1


def test_crc_covers_timestamp():
    """시각 바이트 하나만 바꿔도 CRC 오류가 나야 한다(S0는 kind부터라 통과했다)."""
    bad = bytearray(IMU_FRAME)
    bad[2] ^= 0x01
    st = reader.ReadStats()
    assert list(reader.iter_records(bytes(bad), st)) == [] and st.crc_errors == 1


def test_s0_crc_range_is_rejected():
    """S0 방식(kind부터 CRC)으로 만든 프레임은 현행 리더에서 CRC 오류다."""
    from cane_log.crc import crc16_ccitt_false
    rec = IMU_FRAME[2:-2]
    s0 = b"\xA5\x5A" + rec + struct.pack("<H", crc16_ccitt_false(rec[8:]))
    st = reader.ReadStats()
    assert list(reader.iter_records(s0, st)) == [] and st.crc_errors >= 1


def test_format_versions():
    st = reader.ReadStats()
    recs = list(reader.iter_records(cfg(kinds.LOG_FORMAT_CURRENT) + IMU_FRAME, st))
    assert [r.name for r in recs] == ["CFG", "IMU"] and st.cfg[0][3] == 2
    with pytest.raises(reader.S0FormatUnsupported):
        list(reader.iter_records(cfg(kinds.LOG_FORMAT_S0)))
    with pytest.raises(reader.UnknownLogFormat):
        list(reader.iter_records(cfg(3)))


def test_resync_and_truncation():
    data = b"\x00\xA5\x13garbage" + IMU_FRAME + IMU_FRAME[:9]
    st = reader.ReadStats()
    recs = list(reader.iter_records(data, st))
    assert len(recs) == 1 and st.truncated_tail == 9 and st.skipped_bytes > 0
