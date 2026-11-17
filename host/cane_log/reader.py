"""로그 리더 (명세 §10.1). 현행 형식(버전 2)만 읽는다.

- CRC는 시각 t를 포함한 레코드 전체를 덮는다(S0는 kind부터라 시각이 보호되지 않았다).
- CFG 레코드의 로그 형식 버전이 1이면 S0FormatUnsupported, 2가 아니면 UnknownLogFormat.
- CRC가 틀린 곳에서는 다음 A5 5A로 다시 맞추고 그 횟수를 센다.
- S0 파일에 버전 필드가 아예 없다면 이 리더로는 구분되지 않는다(전부 CRC 오류로 보인다).
"""
from __future__ import annotations

import struct
import sys
from dataclasses import dataclass, field
from pathlib import Path

from .crc import crc16_ccitt_false
from .kinds import (CFG_HEAD_FMT, CFG_HEAD_LEN, CRC_LEN, K_CFG, LOG_FORMAT_CURRENT, LOG_FORMAT_S0, MAGIC,
                    RECORD_HEADER_LEN, Record)


class LogFormatError(Exception):
    pass


class S0FormatUnsupported(LogFormatError):
    pass


class UnknownLogFormat(LogFormatError):
    pass


@dataclass
class ReadStats:
    records: int = 0
    crc_errors: int = 0
    skipped_bytes: int = 0
    truncated_tail: int = 0
    cfg: list[tuple[int, int, int, int]] = field(default_factory=list)
    first_record_offset: int = -1                                    # 처음 CRC가 맞은 프레임의 바이트 위치
    crc_error_offsets: list[int] = field(default_factory=list)       # CRC가 틀린 프레임 머리의 바이트 위치

    @property
    def crc_errors_after_sync(self) -> int:
        """첫 정상 레코드 뒤의 CRC 오류 수. 기록을 레코드 중간에서 시작하면 그 앞의 조각은 세지 않는다."""
        if self.first_record_offset < 0:
            return self.crc_errors
        return sum(1 for o in self.crc_error_offsets if o > self.first_record_offset)


def _check_cfg(rec: Record, stats: ReadStats):
    if len(rec.payload) < CFG_HEAD_LEN:
        raise UnknownLogFormat(f"CFG 레코드가 너무 짧다({len(rec.payload)} B)")
    head = struct.unpack_from(CFG_HEAD_FMT, rec.payload)
    stats.cfg.append(head)
    fmt = head[3]
    if fmt == LOG_FORMAT_S0:
        raise S0FormatUnsupported("S0 형식 미지원(로그 형식 버전 1)")
    if fmt != LOG_FORMAT_CURRENT:
        raise UnknownLogFormat(f"알 수 없는 로그 형식 버전 {fmt}")


def iter_records(data: bytes, stats: ReadStats | None = None):
    stats = stats if stats is not None else ReadStats()
    i, n = 0, len(data)
    while True:
        j = data.find(MAGIC, i)
        if j < 0:
            stats.skipped_bytes += n - i
            return
        stats.skipped_bytes += j - i
        if j + 2 + RECORD_HEADER_LEN > n:
            stats.truncated_tail += n - j
            return
        t_us, kind, plen = struct.unpack_from("<QBB", data, j + 2)
        end = j + 2 + RECORD_HEADER_LEN + plen + CRC_LEN
        if end > n:
            stats.truncated_tail += n - j
            return
        rec_bytes = data[j + 2:end - CRC_LEN]
        (crc,) = struct.unpack_from("<H", data, end - CRC_LEN)
        if crc != crc16_ccitt_false(rec_bytes):
            stats.crc_errors += 1
            stats.crc_error_offsets.append(j)
            stats.skipped_bytes += 1
            i = j + 1
            continue
        rec = Record(t_us, kind, bytes(rec_bytes[RECORD_HEADER_LEN:]))
        if kind == K_CFG:
            _check_cfg(rec, stats)
        if stats.first_record_offset < 0:
            stats.first_record_offset = j
        stats.records += 1
        yield rec
        i = end


def read_file(path) -> tuple[list[Record], ReadStats]:
    stats = ReadStats()
    recs = list(iter_records(Path(path).read_bytes(), stats))
    return recs, stats


def main(argv=None):
    argv = argv if argv is not None else sys.argv[1:]
    if len(argv) != 1:
        print("사용: python -m cane_log.reader <로그 파일>", file=sys.stderr)
        return 2
    try:
        recs, st = read_file(argv[0])
    except LogFormatError as e:
        print(f"거부: {e}", file=sys.stderr)
        return 1
    counts = {}
    for r in recs:
        counts[r.name] = counts.get(r.name, 0) + 1
    print(f"레코드 {st.records}, CRC 오류 {st.crc_errors}, 건너뛴 바이트 {st.skipped_bytes}, 잘린 끝 {st.truncated_tail}")
    for k, v in sorted(counts.items()):
        print(f"  {k}: {v}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
