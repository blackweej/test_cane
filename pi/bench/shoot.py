"""차례 촬영을 n회 하고 측정 원본으로 남긴다 (Pi 4 전용). 선행, 실기 미검증.

  python pi/bench/shoot.py --out /data/f2real --tag s1_d070_p00 --n 10 --switch pins \
      --info stair=S1 D_m=0.70 psi_deg=0 h_u_m=1.172 [--calib /data/calib.json]

측정마다 <out>/<tag>/<번호 3자리>/에 Y 3장과 meta.json을 쓴다. --info의 key=value는 meta.json의 info에 그대로 들어간다
(값이 숫자로 읽히면 숫자). 촬영 시간 통계는 host/f2real/report.py가 낸다. 여기서는 측정마다 한 줄만 찍는다.
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from f2meas import params as fparams  # noqa: E402
from f2meas import record  # noqa: E402
from f2meas.capture import SWITCH_MODES, Capturer, PiBackend  # noqa: E402


def parse_info(items) -> dict:
    out = {}
    for it in items or []:
        k, sep, v = it.partition("=")
        if not sep or not k:
            raise SystemExit(f"--info {it!r}: key=value 형식이어야 한다")
        try:
            out[k] = json.loads(v)
        except json.JSONDecodeError:
            out[k] = v
    return out


def next_index(folder: Path) -> int:
    used = [int(p.name) for p in folder.iterdir() if p.is_dir() and p.name.isdigit()] if folder.exists() else []
    return max(used) + 1 if used else 0


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--tag", required=True, help="조건 이름(폴더 이름)")
    ap.add_argument("--n", type=int, default=1)
    ap.add_argument("--switch", choices=SWITCH_MODES, default=SWITCH_MODES[0])
    ap.add_argument("--info", nargs="*", help="key=value: 계단, D, ψ, 카메라 높이 등")
    ap.add_argument("--calib", type=Path, help="calib.json(calib_id를 기록한다)")
    ap.add_argument("--params", type=Path, default=fparams.DEFAULT_PATH)
    args = ap.parse_args(argv)

    prm = fparams.load(args.params)
    info = parse_info(args.info)
    calib_id = json.loads(args.calib.read_text(encoding="utf-8"))["calib_id"] if args.calib else None
    folder = args.out / args.tag
    ms = prm.unit("ns") / prm.unit("ms")
    cap = Capturer(PiBackend(prm), prm, args.switch)
    cap.init()
    try:
        start = next_index(folder)
        for k in range(start, start + args.n):
            frames, meta = cap.shoot()
            meta.update(tag=args.tag, calib_id=calib_id, info=info)
            dest = record.save(folder / f"{k:03d}", frames, meta)
            sw = " ".join(f"{f.name} {f.meta['switch_ns'] * ms:.0f}" for f in frames)
            print(f"{dest}: 합 {meta['total_ns'] * ms:.0f} ms (측광 {meta['meter_ns'] * ms:.0f}, 전환 {sw}) "
                  f"노출 {meta['lock']['exposure_us']} µs 이득 {meta['lock']['gain']:.2f}")
    finally:
        cap.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
