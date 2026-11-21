#!/usr/bin/env python3
"""실기 로그 ↔ 재생 비교 (명세 §12.2, 시험 3 층 3·4).

    python host/compare.py <실기 로그.bin> [--replay <재생 출력.bin>] [--harness build/host/cane_replay]

--replay가 없으면 하네스(host/replay, 호스트 빌드의 cane_replay)를 돌려 만든다.
재생은 펌웨어 코어1 판정 코드를 소스 그대로 호스트에서 돌리므로(host/replay/replay.h), 같아야 하는 것은 비트 단위로 같아야 한다.
  DECISION 열  (사건 id, 표본 번호, judge 분류, F1 양성). 실기 빌드가 CANE_LOG_DECISION=ON일 때만 실기 로그에 있다.
  EVT 열       (출처, 이전, 새, 인자). 시각은 보지 않는다: 20 ms 틱이 낸 EVT의 레코드 시각은 실기에서는 그 틱을 돈 루프 시각,
               재생에서는 다음 입력 레코드의 시각이라 다를 수 있다(순서와 내용은 같다).
기록이 초기화부터가 아니면(EVT 출처 1 BOOT → STOP이 없음: CANE_LOG_WAIT_HOST 없이 늦게 붙인 기록) 상태가 달라 비트 일치를
기대하지 않는다. 그때는 일치율만 보고하고 종료 코드 3(판정 불가)으로 끝낸다.

종료 코드: 0 일치, 1 불일치, 2 입력·하네스 문제, 3 판정 불가(중간 시작).
"""
from __future__ import annotations

import argparse
import struct
import subprocess
import sys
import tempfile
from collections import Counter
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from cane_log import kinds as k  # noqa: E402
from cane_log.reader import ReadStats, iter_records  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
DEFAULT_HARNESS = ROOT / "build" / "host" / "cane_replay"
EVT_FMT = "<BBBi"
EVT_SRC_NAMES = {1: "모드", 2: "추정기 아래 초음파", 3: "추정기 ToF", 4: "F1 경보", 5: "F2 상승", 6: "F2 하강", 7: "F2 가용",
                 8: "F3 내비", 10: "f3_coord", 14: "포인터 유보", 15: "고장", 16: "F3 포인터 요청"}


def load(path: Path) -> tuple[list, ReadStats]:
    st = ReadStats()
    return list(iter_records(path.read_bytes(), st)), st


def decisions(recs) -> list[tuple]:
    return [struct.unpack(k.DECISION_FMT, r.payload) for r in recs if r.kind == k.K_DECISION]


def evts(recs) -> list[tuple]:
    return [struct.unpack(EVT_FMT, r.payload) for r in recs if r.kind == k.K_EVT]


def started_at_init(recs) -> bool:
    return any(e[0] == 1 and e[1] == 0 and e[2] == 1 for e in evts(recs))


def first_mismatch(a: list, b: list) -> int:
    for i, (x, y) in enumerate(zip(a, b)):
        if x != y:
            return i
    return -1 if len(a) == len(b) else min(len(a), len(b))


def run_harness(harness: Path, log: Path, out: Path) -> str:
    exe = harness if harness.exists() else harness.with_suffix(".exe")
    if not exe.exists():
        raise FileNotFoundError(f"재생 하네스가 없다: {harness} (호스트 빌드: cmake --build build/host)")
    p = subprocess.run([str(exe), str(log), str(out)], capture_output=True, text=True, encoding="utf-8", errors="replace")
    if p.returncode not in (0, 1):
        raise RuntimeError(f"재생 하네스 실패({p.returncode}): {p.stderr.strip()}")
    return p.stdout.strip()


def compare(dev_recs, rep_recs) -> dict:
    da, ra = decisions(dev_recs), decisions(rep_recs)
    de, re_ = evts(dev_recs), evts(rep_recs)
    res = {"dec_dev": len(da), "dec_rep": len(ra), "evt_dev": len(de), "evt_rep": len(re_)}
    res["dec_first_diff"] = first_mismatch(da, ra) if da else None
    res["dec_same"] = sum(x == y for x, y in zip(da, ra))
    res["evt_first_diff"] = first_mismatch(de, re_)
    res["evt_same"] = sum(x == y for x, y in zip(de, re_))
    by_src = {}
    for s in sorted({e[0] for e in de} | {e[0] for e in re_}):
        a = [e for e in de if e[0] == s]
        b = [e for e in re_ if e[0] == s]
        by_src[s] = (len(a), len(b), first_mismatch(a, b))
    res["by_src"] = by_src
    res["dec_ok"] = (not da) or (len(da) == len(ra) and res["dec_first_diff"] == -1)
    res["evt_ok"] = len(de) == len(re_) and res["evt_first_diff"] == -1
    res["dec"], res["evt"] = (da, ra), (de, re_)
    return res


def report(res: dict, init: bool, harness_line: str | None) -> list[str]:
    out = []
    if harness_line:
        out.append(harness_line)
    out.append(f"기록 시작: {'초기화부터(비트 일치 판정)' if init else '중간 시작(비트 일치를 기대하지 않음, 일치율만 보고)'}")
    if res["dec_dev"] == 0:
        out.append("DECISION: 실기 로그에 없음(CANE_LOG_DECISION=OFF 빌드) — EVT만 비교")
    else:
        d = res["dec_first_diff"]
        out.append(f"DECISION: 실기 {res['dec_dev']}, 재생 {res['dec_rep']}, 앞에서부터 같은 수 {res['dec_same']}"
                   + ("" if d == -1 else f", 첫 차이 #{d}: 실기 {res['dec'][0][d] if d < res['dec_dev'] else '없음'}"
                      f" / 재생 {res['dec'][1][d] if d < res['dec_rep'] else '없음'}"))
        if d != -1:
            cnt = Counter((x[2], y[2]) for x, y in zip(*res["dec"]) if x != y)
            out.append("  분류 차이(실기, 재생): " + ", ".join(f"{a}→{b} {n}" for (a, b), n in cnt.most_common(6)))
    e = res["evt_first_diff"]
    out.append(f"EVT: 실기 {res['evt_dev']}, 재생 {res['evt_rep']}"
               + ("" if e == -1 else f", 첫 차이 #{e}: 실기 {res['evt'][0][e] if e < res['evt_dev'] else '없음'}"
                  f" / 재생 {res['evt'][1][e] if e < res['evt_rep'] else '없음'}"))
    for s, (na, nb, fd) in res["by_src"].items():
        out.append(f"  출처 {s:2d} {EVT_SRC_NAMES.get(s, ''):<16} 실기 {na:5d} 재생 {nb:5d}  {'같음' if fd == -1 else f'첫 차이 #{fd}'}")
    return out


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("log", type=Path, help="실기 로그(.bin)")
    ap.add_argument("--replay", type=Path, help="재생 출력(.bin). 없으면 하네스로 만든다")
    ap.add_argument("--harness", type=Path, default=DEFAULT_HARNESS, help="cane_replay 실행 파일")
    a = ap.parse_args(argv)
    if not a.log.exists():
        print(f"compare: 로그가 없다: {a.log}", file=sys.stderr)
        return 2
    line = None
    try:
        if a.replay is None:
            with tempfile.TemporaryDirectory() as d:
                rp = Path(d) / "replay.bin"
                line = run_harness(a.harness.resolve(), a.log.resolve(), rp)
                rep_recs, _ = load(rp)
        else:
            rep_recs, _ = load(a.replay)
        dev_recs, st = load(a.log)
    except (FileNotFoundError, RuntimeError) as ex:
        print(f"compare: {ex}", file=sys.stderr)
        return 2
    if st.crc_errors:
        print(f"compare: 실기 로그 CRC 오류 {st.crc_errors}개 — 그 레코드는 빠진다")
    init = started_at_init(dev_recs)
    res = compare(dev_recs, rep_recs)
    for s in report(res, init, line):
        print(s)
    ok = res["dec_ok"] and res["evt_ok"]
    if not init:
        print("결과: 판정 불가(중간 시작)")
        return 3
    print("결과: " + ("일치" if ok else "불일치 — 실기 ≠ 재생은 그 자체가 결함이다(명세 §12.2의 네 원인 후보부터)"))
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
