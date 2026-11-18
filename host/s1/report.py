"""시험 리포트: 시험 1(센서 벤치)·시험 2(지팡이 장착) 중 로그로 판정하는 항목 (docs/verification.md).
이름의 s1은 옛 단계 번호다.

  python -m s1.report --manifest data/s1/manifest.json --out results/s1/report.md [--test 1|2|all] [--duration-min 3600]

매니페스트(s1.capture가 씀)의 로그마다 목적(purpose)을 보고 항목을 고른다.
  시험 1: purpose에 crc1h·seq1h가 있는 기록(정지 장면 1시간, 옛 C1·C2)
  시험 2: v0 기록(T2-3.1·3.2, 옛 C3), cell1h 기록(T2-4.9, 옛 C4, 막지 않음), 모든 기록(T2-2.4, 옛 R1)
항목 정의와 판정은 s1.checks에 있다. 층 0부터 위로 보고, 가장 아래 실패 층을 첫 의심 위치로 알린다.
종료 코드: 고른 시험의 판정 항목(막지 않는 항목 제외)이 모두 PASS면 0.
판정은 평균이 아니라 최악값으로 본다(CLAUDE.md 테스트 원칙): 주기는 1 s 창 최저, 핑 간격은 최대.
"""
from __future__ import annotations

import argparse
import json
import sys
from datetime import datetime
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from cane_log.params import REGISTRY_SHA256, REGISTRY_VERSION  # noqa: E402

from s1 import checks  # noqa: E402
from s1.analyze import analyze_file, parse_scene  # noqa: E402


def render_md(evals: list[checks.TestEval], manifest: Path, dur_min: float) -> str:
    out = ["# 시험 리포트 (로그로 보는 항목)", "",
           f"- 만든 시각: {datetime.now().isoformat(timespec='seconds')}",
           f"- 매니페스트: `{manifest.as_posix()}`",
           f"- 호스트 레지스트리: v{REGISTRY_VERSION}, SHA-256 앞 8자 `{REGISTRY_SHA256[:8]}`",
           f"- 1시간 기준: {dur_min:.0f} s", "",
           "| 시험 | 판정 | 가장 아래 실패 층 |", "| --- | --- | --- |"]
    for te in evals:
        low = "—" if te.lowest is None else f"{te.lowest} ({checks.LAYERS[te.test][te.lowest]})"
        out.append(f"| {checks.TESTS[te.test]} | **{te.result}** | {low} |")
    for te in evals:
        out += [""] + checks.render_test_md(te)
    out += ["", "## 이 리포트가 보지 않는 것", "",
            "- 시험 3(알고리즘 정확도) 전부, 시험 1·2의 측정·세션 뒤 항목. 번호와 기준은 `docs/verification.md`에 있다.",
            "- 실기 동작 그 자체. 위 판정은 시험자가 잰 로그로만 나온다.", ""]
    return "\n".join(out)


def load_manifest(path: Path) -> list[dict]:
    data = json.loads(path.read_text(encoding="utf-8"))
    return data["logs"] if isinstance(data, dict) else data


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--manifest", type=Path, required=True)
    ap.add_argument("--out", type=Path, required=True, help="리포트 .md (같은 이름 .json도 쓴다)")
    ap.add_argument("--test", choices=("1", "2", "all"), default="all")
    ap.add_argument("--duration-min", type=float, default=checks.DEFAULT_DURATION_S)
    a = ap.parse_args(argv)
    entries = load_manifest(a.manifest)
    base = a.manifest.parent
    reps = [analyze_file(base / e["file"], parse_scene(e.get("scene_down")), parse_scene(e.get("scene_up")))
            for e in entries]
    tests = [1, 2] if a.test == "all" else [int(a.test)]
    evals = [checks.evaluate_test(t, entries, reps, a.duration_min) for t in tests]
    a.out.parent.mkdir(parents=True, exist_ok=True)
    a.out.write_text(render_md(evals, a.manifest, a.duration_min), encoding="utf-8")
    a.out.with_suffix(".json").write_text(json.dumps(
        {"manifest": a.manifest.as_posix(), "registry_version": REGISTRY_VERSION, "duration_min_s": a.duration_min,
         "tests": [checks.test_to_json(te) for te in evals]}, ensure_ascii=False, indent=1, default=str),
        encoding="utf-8")
    for te in evals:
        low = "" if te.lowest is None else f"  가장 아래 실패 층 {te.lowest}({checks.LAYERS[te.test][te.lowest]})"
        print(f"{checks.TESTS[te.test]}: {te.result}{low}")
    print(f"리포트: {a.out}")
    return 0 if all(te.result == checks.PASS for te in evals) else 1


if __name__ == "__main__":
    sys.exit(main())
