# F2 측정 실측 영상 시험 절차 (선행, 실기 미검증)

카메라 노징 검출(`pi/f2meas`)을 실제 계단 영상으로 시험하는 절차다. 시험 2의 N2(T2-4.8, T3-2.13)가 아니다. Pico 연동(UART, POSES)은 하지 않는다.
시험 번호(`docs/verification.md`): 0단계 = T1-1.20, 단계 A·0′·2·B = T1-1.21(자료), 그 정확도 = T3-2.12, 단계 C = T1-4.11(M12), 단계 D = T1-1.21(나중).
보고와 커밋에 "선행, 실기 미검증"을 적는다. 계획 배경: 2026-11-17 사용자 결정(Pi 위 실행까지, 자세는 체커보드 먼저·Pico IMU 나중, [미결] 두 건은 실측으로 판단).

도구:

| 도구 | 어디서 | 하는 일 |
| --- | --- | --- |
| `pi/bench/shoot.py` | Pi | 차례 촬영 A1 → B → A2를 n회, 측정 원본(Y 3장 + meta.json)으로 저장 |
| `pi/bench/calibrate.py` | PC·Pi | 체커보드 → calib.json(내부·왜곡·위↔아래 외부·중력) |
| `pi/bench/run_set.py` | PC·Pi | 측정 원본 묶음 → 측정마다 결과 한 줄(JSON Lines). `--stage image` / `full` |
| `host/f2real/report.py` | PC | 결과 + 정답 → `report.md`, 실패 사례 겹쳐 그림 |

측정 원본은 `data/f2real/`(gitignore), 보고서는 `results/f2real/<세트>/`에 둔다.

## 0. Pi 준비

1. Pi에 저장소의 `pi/`, `tools/`, `params/`를 같은 배치로 올린다(`pi/f2meas/params.py`가 상대 경로로 읽는다).
2. `pi/requirements.txt`의 VERIFY를 확인한다: picamera2·gpiozero는 apt 패키지(`python3-picamera2`, `python3-gpiozero`)인지, numpy·opencv 휠 버전.
3. 어댑터: Arducam V2.2 문서대로 카메라 설정과 I²C를 켠다. `i2cdetect`로 0x70이 어느 버스에 보이는지 확인한다. 예제는 버스 1(AdapterTestDemo.py)과 10(previewOpencv.py)을 섞어 쓴다. 보이는 버스가 1이 아니면 `CAP.MUX_I2C`의 bus를 고치고 `params_version`을 올린다. 확인한 설정은 이 문서에 적는다.
4. 위 카메라를 어댑터 A 포트, 아래 카메라를 B 포트에 꽂는다(`CAP.MUX_CH_U`, `CAP.MUX_CH_L`).
5. 동작 확인: `python3 pi/bench/shoot.py --out /data/f2real --tag smoke --n 1`. 셋째 줄에 노출·이득이 찍히고, A1·A2는 위 카메라, B는 아래 카메라 영상이어야 한다.

## 단계 A. 손으로 든 촬영 (지그 없이)

손으로 잡으면 두 카메라의 상대 자세가 고정되지 않아 높이는 잴 수 없다. 카메라마다 선이 나오는지, 그리고 A1–A2 흔들림 자료만 모은다.

```bash
# Pi: 상승 계단 2–3곳 × D 0.7·1.0 m × 정면·±20°, 조건마다 10회
python3 pi/bench/shoot.py --out /data/f2real/handheld --tag s1_d070_p00 --n 10 --info stair=S1 D_m=0.70 psi_deg=0
# PC(또는 Pi)
python pi/bench/run_set.py --set data/f2real/handheld --stage image --out results/f2real/handheld/results.jsonl
cd host && python -m f2real.report --results ../results/f2real/handheld/results.jsonl --out ../results/f2real/handheld \
    --set ../data/f2real/handheld --overlay all
```

`report.md`에서 볼 것:
- 선 수: 겹쳐 그린 그림에서 눈으로 센 노징 수와 비교한다.
- σ_β.
- 중복 후보 비율([미결] 2).
- ψ 퍼짐.
- A1–A2 |Δβ| 분포(MOTION 문턱 근거).

## 단계 0′. 고정 지그

- 곧은 막대에 두 카메라를 **위아래로** 0.40 m 띄워 단다. 막대는 연직으로 세운다. 좌우로 나란히 달면 노징(수평선)에 시차가 생기지 않아 잴 수 없다.
- 위 카메라는 하향 약 45°, 아래 카메라는 약 30°. 높이는 바닥에서 렌즈 중심까지 약 1.17 m / 0.77 m.
- 각도와 간격은 대략이면 된다. 정확한 값은 보정이 잰다. 다만 줄자로 잰 값은 적어 둔다.
- **보정한 뒤에는 두 카메라가 서로 움직이면 안 된다.** 부딪혔으면 다시 보정한다. 삼각대에 세워 찍는다.

## 단계 2. 보정

```bash
# 보드를 여러 자세로(가깝게·멀게·기울여) 20장 이상. 한 측정 동안 보드는 멈춰 있어야 한다(A1과 B를 차례로 찍는다)
python3 pi/bench/shoot.py --out /data/f2real/calib_boards --tag b --n 1      # 자세마다 반복
# 보드를 바닥에 평평하게 눕혀 위 카메라에 보이게, 위치를 바꿔 5장 이상
python3 pi/bench/shoot.py --out /data/f2real/calib_floor --tag f --n 1
python pi/bench/calibrate.py --boards data/f2real/calib_boards --floor data/f2real/calib_floor \
    --cols <안쪽 코너 가로> --rows <세로> --square-mm <칸 크기> --calib-id 1 --out data/f2real/calib.json
```

출력의 기저선이 줄자 값과 몇 mm 안에 맞는지, RMS(보통 1 px 아래), 중력 최대 벗어남(작을수록 좋다)을 본다.
calib_id는 보정할 때마다 1씩 올린다(`CAM.CALIB_ID`).

## 단계 B. 고정 지그 정지 촬영

정답 `data/f2real/truth.yaml`:

```yaml
stairs:
  S1:  {risers_mm: [172, 171, 170, 171, 170], treads_mm: [281, 280, 280, 279], note: "1층 계단"}
  S1b20: {risers_mm: [172, 191, 150, 171, 170], treads_mm: [281, 280, 280, 279], note: "S1, 둘째 디딤판에 20 mm 판"}
```

- `risers_mm[0]` = 바닥 → 첫 노징(첫 디딤판 앞 모서리), 그다음은 노징 → 노징 **연직** 높이. 수준기와 자로 3회 재서 평균을 적는다.
- `treads_mm[k]` = 노징 k → k+1 수평거리.
- 판을 올린 경우는 판을 올린 채 다시 잰 값을 다른 이름(`S1b20`)으로 적는다.

측정마다 `--info`에 적을 것:
- `stair`: 위 이름.
- `D_m`: 카메라 바로 아래 바닥 점에서 첫 노징 선까지 **바닥을 따라 잰 수평 수직거리**. 높이가 아니다.
- `psi_deg`.
- `h_u_m`: 바닥에서 위 카메라 렌즈 중심까지, 연직.

```bash
python3 pi/bench/shoot.py --out /data/f2real/jig --tag s1_d100_p00 --n 10 --calib /data/f2real/calib.json \
    --info stair=S1 D_m=1.00 psi_deg=0 h_u_m=1.172
python pi/bench/run_set.py --set data/f2real/jig --stage full --calib data/f2real/calib.json --floor-sigma-mm 3 \
    --out results/f2real/jig/results.jsonl
cd host && python -m f2real.report --results ../results/f2real/jig/results.jsonl --truth ../data/f2real/truth.yaml \
    --out ../results/f2real/jig --set ../data/f2real/jig --calib ../data/f2real/calib.json --overlay fail
```

조건표(약 400 시퀀스):
- 상승 계단 3곳 × D {0.7, 0.85, 1.0, 1.2 m} × ψ {0, ±15°}.
- 판 20·30 mm × D {0.7, 1.0 m}.
- ψ ±40°(OFF_AXIS 자료).
- 평지·벽 앞(계단 없음).
- 조명 하위 집합(실내, 밝은 낮, 어두운 계단).

`--floor-sigma-mm`은 카메라 높이를 줄자로 잰 표준편차다. 첫 단(바닥 → 첫 노징)의 σ에만 들어간다.

## 단계 C. Pi 위 시간 (M12)

```bash
python3 pi/bench/shoot.py --out /data/f2real/m12 --tag pins --n 100 --switch pins
python3 pi/bench/shoot.py --out /data/f2real/m12 --tag reopen --n 100 --switch reopen
python3 pi/bench/run_set.py --set /data/f2real/jig --stage full --calib /data/f2real/calib.json --floor-sigma-mm 3 --out /data/f2real/pi_results.jsonl
```

- 보고서의 "촬영" 표: 전환 방식별 합·측광 시간의 99 백분위·최대. `CAP.SWITCH_T`의 근거로 쓴다. 레지스트리는 고치지 않고 보고한다.
- "시간" 표: Pi 계산 시간.
- PC 결과와 Pi 결과를 비교한다. 같은 원본·같은 params_version이면 같은 결과여야 한다(최종 v3 §1.1).

## 아직 없는 것, 남은 VERIFY

- 광도 항 호모그래피(그 항 0으로 실행), 공통 모드 공분산(0), A1–A2 평균(A1만), MOTION·OFF_AXIS 판정(자료만).
- Pico IMU 자세 비교(단계 D, 나중): 지그에 Pico를 붙이고 `host/s1/capture.py`로 같이 기록.
- GPIO23 촬영 펄스(Pico 연동 때).
- VERIFY:
  - 어댑터 I²C 버스.
  - pins 방식에서 set_controls가 고른 센서에 닿는지(meta.json의 프레임별 노출·이득으로 확인).
  - picamera2 YUV420 배열 모양과 메타데이터 키.
  - Pi 휠 버전.
