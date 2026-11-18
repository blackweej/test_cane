# S1 실기 측정 절차 (1단계 통과 조건)

1단계 펌웨어는 판정 없이 원시 센서를 USB CDC로 기록한다. 아래 네 조건은 실기 측정으로만 판정된다.
이 저장소가 확인한 것은 호스트 빌드, 레코드 배치(C·Python 일치), CRC, 코어0 RAM 검사, 분석·리포트 도구의 합성 로그 시험까지다.

| 조건 | 기록 목적(purpose) | 판정 |
| --- | --- | --- |
| C1 1시간 기록에서 CRC 오류 0, 버린 IMU 레코드 수 보고 | `crc1h` | 한 부팅 ≥ 3600 s, 첫 정상 레코드 뒤 CRC 오류 0. 버린 수는 숫자로 보고 |
| C2 순차 발사 1시간 동안 가짜 에코 0, 두 채널 주기 ≥ 10 Hz | `seq1h` | 채널마다 1 s 창 최저 핑 수 ≥ USU.RATE_MIN, 핑 간격 최대 ≤ 100 ms, 장면 기준 밖 유효 거리 0 |
| C3 V0 로그 세트 수집 | `v0` + `--scene` | 실내 indoor, 보도 sidewalk, 경사 slope, 연석 curb, 직사광 sunlight, 비스듬한 스윕 oblique_sweep 각 1개 이상 |
| C4 셀 전원 1시간 자동 꺼짐 0 | `cell1h` | `--power cell --vbus cut`으로 기록, 한 부팅 ≥ 3600 s, 2 s 넘는 공백 0 |

## 1. 빌드와 올리기

```bash
python tools/gen_params.py
cmake -S firmware -B build/fw -G Ninja -DPICO_BOARD=pico2_w -DPICO_PLATFORM=rp2350-arm-s \
      -DCANE_LOG=usb -DCANE_BLE_ARCH=poll -DCANE_FLASH_POLICY=idle_only
cmake --build build/fw          # 링크 뒤 check_ram이 자동으로 돈다
```

`build/fw/cane_fw.uf2`를 BOOTSEL 모드의 Pico에 끌어 넣는다. 펌웨어가 돌고 있으면 포트를 1200 bps로 열어 BOOTSEL로 재부팅할 수 있다.

## 2. 기록

`host/` 폴더에서 `.venv`의 Python으로 실행한다. 포트 번호는 장치 관리자에서 확인한다.

```bash
cd host
# C1·C2: 정지 장면 1시간 (예: 아래 초음파 앞 1.0 m 벽, 위 초음파 앞은 비움)
python -m s1.capture --port COM5 --purpose crc1h --purpose seq1h --scene indoor \
       --power usb --vbus connected --scene-down 0.9:1.1 --scene-up none --minutes 65
# C4: 셀 전원 1시간. VBUS를 끊은 데이터 전용 USB 케이블을 쓴다
python -m s1.capture --port COM5 --purpose cell1h --scene indoor --power cell --vbus cut --minutes 65
# C3: V0 세트 (장면마다, 길이는 시험자가 정한다)
python -m s1.capture --port COM5 --purpose v0 --scene sidewalk --power usb --vbus connected
```

- 로그는 `data/s1/`에 그대로 쓰이고 `data/s1/manifest.json`에 한 줄씩 더해진다.
- 포트를 열면 펌웨어가 CFG와 S1INIT를 다시 낸다. 펌웨어를 켠 뒤 언제 붙여도 형식 버전을 받는다.
- 포트가 닫혀 있던 동안의 레코드는 남지 않는다. 기록은 포트를 연 순간부터 시작하고, 그 전에 넣지 않은 수는 S1STAT `unconn`에 있다. 2026-11-17 이전 펌웨어는 부팅 직후의 묵은 버퍼를 먼저 내보내 공백·주기 판정(C2, C4)을 깨뜨렸다. 그 펌웨어로 받은 기록은 판정에 쓰지 않는다.
- **가짜 에코 판정에는 장면 기준이 필요하다.** `--scene-down`/`--scene-up`에 정지 장면에서 그 채널이 봐야 할 거리 범위(m) 또는 `none`(표적 없음)을 준다.
  기준 밖의 유효 거리를 "가짜 에코 의심"으로 센다. 기준이 없으면 리포트가 "판정 불가"로 둔다. 원문에 다른 판정 규칙이 없어서다.
- **셀 시험에서 VBUS를 끊는 이유:** VBUS가 이어져 있으면 노트북이 Pico를 먹여 셀 출력이 꺼져도 리셋되지 않는다(명세 §10.3).
  TinyUSB는 VBUS 감지를 강제로 켜 두므로(pico-sdk 2.3.1 `dcd_rp2040.c` 364행) VBUS 없이도 열거될 것이다(VERIFY: 실기).

## 3. 분석과 리포트

```bash
cd host
python -m s1.analyze ../data/s1/<로그>.bin --scene-down 0.9:1.1 --scene-up none   # 로그 하나의 측정값(JSON)
python -m s1.report --manifest ../data/s1/manifest.json --out ../results/s1/S1_report.md
```

리포트(.md와 .json)에는 조건별 PASS / FAIL / 판정 불가와 근거 수치가 들어간다. 종료 코드는 네 조건이 모두 PASS일 때만 0이다.

## 4. 함께 볼 값 (판정에는 쓰지 않음)

- **DEN(S0 M7-0):** analyze의 `imu.den_rising` ÷ `us.down.pings`가 1에 가까워야 DEN이 FIFO에 남는 것이다. 0이면 배선(GP11 → 칩 INT2)부터 본다. 그래도 0이면 ADR-004 후퇴안이다. 움직이는 표적에서 `clock.rms_us_max`가 커지면 표시가 펄스 내림 뒤에 찍히는 것이다(`docs/s1_bringup.md`).
  `clock.rms_us_max`·`max_us_max`를 TIME.CLK_RESID(0.5·2.0 ms)와 비교한다.
- **S1STAT 계수기:** `us_ovr`·`us_rst`(바퀴가 US.FRAME을 넘음), `gap_viol`(I12), `fifo_ovr`, `int_miss`, `tof_poll`(INT 없이 읽은 프레임), `assert`.
- **ToF:** `tof.read_ms_max`(TOF.READ_T 20 ms 가정), `valid_zone_share`(TOF.VALID_STATUS 임시값 5·9 기준), `dup_frames`(같은 프레임을 두 번 읽은 수, 0이어야 한다), `period_ms_median`과 `rate_cfg_hz`(실제 주기와 설정 TOF.RATE. 첫 기동 실측은 90 ms로 설정 15 Hz와 다르다, `docs/s1_bringup.md` §5).
- **위 초음파 무에코 유지 시간(M11):** 앞이 빈 장면에서 `up.fall_timeout`이 거의 모든 핑이면 HC-SR04P가 USU.NOECHO_HOLD(임시 38 ms)보다 오래 핀을 붙잡는다는 뜻이다.
