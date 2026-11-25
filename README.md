# test_cane — 스마트 지팡이 시험 저장소

스마트 지팡이 원본 저장소에서 **시험에 필요한 것 전부**(펌웨어, 레지스트리, 검사·분석 도구, Pi 측정 서비스, 시험 문서)를 옮긴 것이다.
원본 커밋 `7d46ab7`(브랜치 `s2-ref-ahead`), 옮긴 날 2026-11-25. 이 파일과 `.gitignore`·`EXPORT_SOURCE.txt`만 원본에 없다.
원본에서 `tools/export_test_cane.py`로 다시 만든다(`submissions/`는 지우지 않는다).

**지금 펌웨어:** 릴리스 `s3-2026-11-25`의 `cane_fw.uf2`(펌웨어 판 13, 레지스트리 v21). **모두 실기 미검증이다.**
레지스트리가 바뀌어 이전 릴리스는 기록기가 거절하니(T1-0.2) **반드시 다시 굽는다.** 옛 릴리스로 새 기록을 찍지 않는다.

**이 문서에는 남은 시험만 있다.** 끝난 것(센서 하나씩 기동, 1시간 정지 기록, 6면 정지 기록, 초음파 앞뒤 기록)은 뺐다.
**IMU 보드를 바꾸거나 다시 납땜했으면** 가속도 보정값이 틀려지니 원본 쪽에 알린다(6면 기록을 다시 찍어야 한다).

**시험한 사람이 할 일은 둘뿐이다:** 아래 절차대로 기록하고, §5대로 `submissions/`에 올린다(`python tools/pack_results.py`).
판정·해석·레지스트리 반영은 원본 쪽에서 한다.

## 할 일 (위에서 아래로, 하나 끝나면 바로 올린다)

마감은 2026-12-02 무렵이다. 감지(F1·F2 감지)와 길찾기(F3)가 먼저다.

**지금 바로 (책상, 지팡이 없음)**

| 순서 | 할 일 | 번호 | 기록 | 절차 | 멈추고 올릴 때 |
| --- | --- | --- | --- | --- | --- |
| 1 | PC 시험, 펌웨어 굽기 | 시험 3 층 0·1 | — | §0 | `pytest` 실패 |
| 2 | **ToF 주기 시험**(벽 앞 2분): 주기가 66.7 ms(15 Hz)인지, 유효 존이 줄지 않는지 | T1-1.13, 1.15, 1.16 | 2분 | §4.1 | T1-2.5나 T1-2.11 실패 |
| 3 | **손에 들고 가만히 서 있기**: 손떨림이 정지로 잡히는지 | T3-2.3 선행 | 2분 | §4.1 | — |
| 4 | 진동·버튼, **포인터 영점 → `PTR.ENC_ZERO`** | T1-1.22, T2-0.2 | 3분 | §4.3 | — |
| 5 | BLE 왕복 나머지: **페어링**, **앱으로 1 Hz**, **nav_status 순번 반향** | T1-4.8 | 5분 | §4.4 | — |
| 6 | Pi 없이 측정 시간 초과 | T1-4.12 | 10분 | §4.7 | — |
| 7 | 재생 비교(`cane_fw_replay.uf2`) | T3-3.2, T3-4.1 | 5분 | §4.8 | — |

**나란히 (사람이나 장비가 따로 있을 때)**

| 할 일 | 번호 | 절차 | 필요한 것 |
| --- | --- | --- | --- |
| **보행 기록 V0**: 장면 여섯 개, 각 2–3분 | T2-3.1, T2-3.2, T2-2.4 | §4.2 | 센서를 붙인 지팡이, 들고 다닐 노트북 |
| F2 카메라 촬영 → 지그·보정·지그 정지 촬영 | T1-1.20, T1-1.21, T3-2.12 | §4.6 | Pi + 카메라 2 + 어댑터 + 지그 |
| Pi와 측정, 5 V 버스, Pi 강제 차단 100회 | T1-4.11, 3.3, 3.2, 3.4 | §4.7 | Pi 4, 전압계·전류계 |
| 셀 전원 1시간(막는 조건 아님) | T2-4.9 | §4.10 | 셀 전원, 장착 |

**영점을 넣은 다음 펌웨어를 받은 뒤** (아직 하지 않는다)

| 할 일 | 번호 | 절차 |
| --- | --- | --- |
| 포인터: `ptr` → `ptr_behind` → `ptr_slip` → **`ptr_stall`은 마지막** | T1-4.2, 4.3, 4.7, 4.6, 4.4, 4.5 | §4.5 |
| I17 실기 | T1-4.10 | §4.7 |
| 포인터 듀티, F3 정확도 | T2-4.5, T3-2.11 | §4.9 |

- V0 보행 기록에는 센서마다 붙인 높이와 각도를 NOTES.md에 적는다. 지금 펌웨어의 원시값도 정지 판정(`STILL.TH`)과 거짓 정지를 보는 첫 자료다.
- `ptr_stall` 뒤에는 그 전원 켜짐 동안 포인터를 쓰지 못한다. 그래서 마지막에 한다.
- 포인터가 목표를 가리키려면 F3 오프셋이 먼저 잡혀야 한다. 앱을 켜고 속도 게이트(`F3.GATE_SPEED`, 0.8 m/s) 넘게 곧게 걸은 뒤 시작한다.
- 하지 않는 것: BLE 차단 시간(T1-4.9, 절차 원문 대기), 세션 4 항목(T1-3.5·3.6·4.13–4.16), 장착 종단·사람 시험(T2-4.1–4.4·4.7·4.8, T2-5.x).

## 들어 있는 것, 빠진 것

| 경로 | 내용 |
| --- | --- |
| `firmware/` | Pico 2 W 펌웨어 전체, 호스트 C 시험, 판정 코드(`algo/`) |
| `params/` | Pico 수치 레지스트리 `registry.yaml`, Pi 측정 조정값 `f2_nosing_params.yaml` |
| `tools/` | 상수 생성기, 빌드 전 검사, `check_all.py`, **결과 묶기 `pack_results.py`** |
| `host/cane_log/`, `host/s1/` | 로그 리더, 기록기(`s1.capture`), 분석, 시험 1·2 리포트, F3 정확도(`s1.f3acc`) |
| `host/pisim.py` | Pi 흉내(PC를 Pi 자리에): Pico 측정 경로의 시간 초과 시험 |
| `host/replay/`, `host/compare.py` | 실기 로그를 판정 코드에 다시 먹이는 재생, 실기 ↔ 재생 비교(시험 3 층 3·4) |
| `host/ref/`, `host/f2sim/`, `host/f2real/` | 기준 구현(Python), F2 시뮬레이션, F2 카메라 실측 리포트(시험 3) |
| `pi/` | Pi 4 측정 서비스(`f2meas/service.py`), 설치(`pi/system/`), 카메라 시험 도구(`pi/bench/`) |
| `contract/` | 앱·Pi와의 바이트 계약 기준 벡터 |
| `docs/verification.md` | **시험 셋의 모든 항목 번호·기준·실패하면 볼 곳**(시험 1·2·3, 층별) |
| `docs/test1_bench.md` | 시험 1 절차(센서 하나씩, 1시간 기록, §9 세션 3 벤치) |
| `docs/f2real_measure.md` | F2 카메라 실측 영상 시험 |
| `submissions/` | **시험 결과를 올리는 곳**(§5) |

빠진 것: 명세(`docs/firmware_spec.md`), 개발 문서(`CLAUDE.md`, `docs/dev_sessions.md`, `docs/code_guide.md`, `docs/repo_layout.md`,
`docs/formula_map.md`), 원본의 결과물(`results/`). 문서·주석이 "명세 §…"를 가리키는 곳은 원본 저장소를 본다.

## 0. 준비 (한 번)

1. **Python 3.11**을 깔고 저장소 폴더에서
   `python -m venv .venv` → `.venv\Scripts\python -m pip install -r requirements.txt`(Windows) 또는 `.venv/bin/python -m pip …`.
   아래 명령의 `python`은 이 `.venv`의 것이다. Git Bash에서 한글이 깨지면 `PYTHONUTF8=1`을 붙인다.
2. **PC 시험이 도는지** 먼저 본다: `python -m pytest`. 실패하면 기록하지 말고 그 출력을 §5대로 올린다.
3. **펌웨어 굽기.** GitHub의 Releases에서 `s3-2026-11-25`의 `cane_fw.uf2`를 받는다. Pico의 BOOTSEL을 누른 채 USB를 꽂고
   `RP2350` 드라이브에 끌어 넣는다. 재생 비교(§4.8)를 할 때만 같은 릴리스의 `cane_fw_replay.uf2`를 쓴다.
4. **포트 확인.** 장치 관리자 "포트(COM & LPT)"의 새 COM 번호를 `--port`에 쓴다.
5. (선택) **직접 빌드**: pico-sdk ≥ 2.0, arm-none-eabi-gcc, CMake, Ninja, 호스트 gcc. 저장소·툴체인은 영문 경로에 둔다.
   ```bash
   python tools/gen_params.py
   cmake -S firmware -B build/fw -G Ninja -DPICO_BOARD=pico2_w -DPICO_PLATFORM=rp2350-arm-s \
         -DCANE_LOG=usb -DCANE_BLE_ARCH=poll -DCANE_FLASH_POLICY=idle_only
   cmake --build build/fw                         # build/fw/cane_fw.uf2
   cmake -S firmware -B build/host -G Ninja -DCANE_HOST=ON && cmake --build build/host && ctest --test-dir build/host
   python tools/check_all.py                      # 전부(--no-fw: 펌웨어 빌드 생략)
   ```
   재생 비교와 시험 3 층 3 도구(`host/compare.py`)는 `build/host`가 있어야 한다.

**기록기 공통.** 모든 기록은 `cd host` 뒤
`python -m s1.capture --port COM5 --purpose <목적> --scene <장면> --power usb|cell --vbus connected|cut --minutes <분> [--notes "…"]`.
기록은 `data/s1/S1_*.bin`, 목록은 `data/s1/manifest.json`에 쌓인다. 시작 1–2 s 안에 펌웨어 판·레지스트리를 확인하고 다르면 멈춘다.
끝나면 그 기록의 층 표를 찍는다. **목적(`--purpose`)이 판정 항목을 고른다**(§2 표의 "목적" 칸). 기록 중 일어난 일(사람이 지나감,
손으로 막음 등)과 그 시각은 `--notes`나 §5의 NOTES.md에 적는다.

## 1. 지금 막혀 있거나 확인 중인 값

| 값 | 지금 | 무엇으로 정하나 |
| --- | --- | --- |
| `PTR.ENC_ZERO`(포인터 정면 영점) | 없음: 포인터를 구동하지 않는다(PTR 상태 6, 원값각만 기록) | §4.3 영점 기록 |
| `TOF.INT_T`(ToF 적분 시간) | 시험값 14 ms(이전 20 ms에서는 주기가 89–91 ms였다) | §4.1 벽 앞 2분 |
| `STILL.TH`(정지 판정 문턱) | 임시값 3.0(가속도 보정과 함께). 손떨림이 크면 정지가 안 잡힐 수 있다 | §4.1 손에 든 기록, §4.2 보행 기록 |

켤 때 고장 부호가 한 번 울리는 것은 정상이다(`PTR.ENC_ZERO`가 없어 FAULT PARAM_MISSING).
**책상에 두고 오래 기다려도 정지가 안 잡히면**(자이로 바이어스가 약 1.4 °/s를 넘는 전원) 그 기록을 올린다.

## 2. 기록 목적표

번호와 기준은 `docs/verification.md`. "로그 도구" = 기록을 올리면 `s1.report`가 판정한다. "측정" = 시험자가 계기로 잰 값을 NOTES.md에 적는다.

| 시험 | 번호 | 목적(`--purpose`) | 판정 |
| --- | --- | --- | --- |
| ToF 주기·유효 존, 손에 든 정지 | T1-1.13·1.15·1.16, T3-2.3 선행 | (없음, `--dir ../data/s1_next`) | 로그 도구 / 원본에서 값 계산 |
| 액추에이터 단품·포인터 영점 | T1-1.22, T2-0.2 | (없음, `--dir ../data/s1_act`) | 눈 + 로그, 원본에서 값 계산 |
| BLE 왕복 | T1-4.8 | `ble` | 로그 도구 |
| Pi 없이 시간 초과 | T1-4.12 | `tmo` | 로그 도구 |
| Pi와 측정 | T1-4.11, T1-3.3 | `meas` | 로그 도구 |
| I17 실기 | T1-4.10 | `i17` | 로그 도구(영점 뒤) |
| 포인터 | T1-4.2–4.4·4.6·4.7 | `ptr`·`ptr_stall`·`ptr_slip`·`ptr_behind` | 로그 도구(영점 뒤) |
| 포인터 역구동·백래시 | T1-4.5 | — | 측정(영점 뒤) |
| 5 V 버스, Pi 강제 차단 100회 | T1-3.2, T1-3.4 | — | 측정 |
| F2 카메라 | T1-1.20, T1-1.21, T3-2.12 | — | `pi/bench`, `host/f2real` |
| 보행 기록 V0 | T2-3.1, T2-3.2, T2-2.4 | `v0` | 로그 도구 |
| 셀 1시간 | T2-4.9 | `cell1h` | 로그 도구 |
| 포인터 듀티, F3 정확도 | T2-4.5, T3-2.11 | `v0` | 로그 도구, `s1.f3acc`(영점 뒤) |
| 재생 결정성·실기 = 재생 | T3-3.2, T3-4.1 | 아무 목적 | `host/compare.py` |
| PC 시험 | 시험 3 층 0·1 | — | `pytest`, `ctest` |

## 4. 절차

### 4.1 ToF 주기(T1-1.13·1.15·1.16)와 손에 든 정지(T3-2.3 선행)

**ToF.** 센서 묶음을 **평평한 벽 앞 약 1 m**에 놓고 움직이지 않는다. 두 초음파도 같은 벽을 보게 한다.

```bash
cd host
python -m s1.capture --port COM5 --scene tof --power usb --vbus connected --scene-down 0.9:1.1 --minutes 2 --dir ../data/s1_next --notes "벽 1 m, ToF"
```

- 볼 것: 층 표의 **T1-1.15 주기 중앙값이 66.7 ms 근처**(이전에는 89–91 ms), T1-1.16 유효 존 비율이 1.000 근처(이전 1.000). 다른 거리(0.5 m, 2 m)로 한 번씩 더 찍으면 좋다.
- **T1-2.5와 T1-2.11이 FAIL이면 멈추고 그 기록을 올린다.** T1-1.13(모든 프레임을 INT로 읽음)은 1시간에 2번 어긋난 적이 있어 적어 둔다.

**손에 든 정지.** 센서 묶음을 **지팡이처럼 손에 쥐고 가만히 서서** 2분. 중간에 10 s쯤 앉지 않는다. 손을 바꿔도 된다(바꾼 시각을 적는다).

```bash
python -m s1.capture --port COM5 --scene still_hand --power usb --vbus connected --minutes 2 --dir ../data/s1_next --notes "손에 든 정지"
```

### 4.2 보행 기록 V0 (T2-3.1, T2-3.2, T2-2.4)

장면 여섯 개(`indoor` 실내, `sidewalk` 보도, `slope` 경사, `curb` 연석, `sunlight` 직사광, `oblique_sweep` 비스듬한 스윕)마다 2–3분:

```bash
cd host
python -m s1.capture --port COM5 --purpose v0 --scene sidewalk --power usb --vbus connected --minutes 3
```

### 4.3 액추에이터 단품 (T1-1.22)과 포인터 영점 (T2-0.2)

1. 1분 기록을 켠다(`--scene act --minutes 3 --dir ../data/s1_act`).
2. **진동(GP27)**: 전원을 넣으면 고장 부호가 한 번 울린다(`PTR.ENC_ZERO`가 없어 FAULT PARAM_MISSING, §1). 울리는지 적는다.
   **버튼(GP6)**: 짧게 1번, 그 뒤 길게(2 s) 1번(BLE 페어링 창:
   폰에서 `CANE`이 보이는지). 누른 시각을 NOTES.md에.
3. **영점**: 서보 전원은 펌웨어가 켜지 않는다(영점이 없으면 구동하지 않는다). 포인터 출력축을 손으로 **손잡이 정면**에 맞추고 30 s 둔다.
   그다음 오른쪽 끝(+90°), 왼쪽 끝(−90°)에 각각 10 s씩 둔다. 그 순서와 시각을 NOTES.md에 적는다. 원본에서 PTR 레코드의 원값각으로
   `PTR.ENC_ZERO`·`PTR.ENC_DIR`를 정해 새 릴리스를 낸다. 지팡이 조립 뒤에는 정면 지그로 한 번 더 한다(T2-0.2).
4. Pi 전원 스위치(GP13): §4.7에서 Pi가 켜지는지로 본다.

### 4.4 BLE 왕복 (T1-4.8)

**받은 것(2026-11-24, nRF Connect):** 연결·MTU 247·쓰기 5번이 바이트까지 맞게 도착. **남은 것:** 페어링(그 기록은 `pair_ok=0`, 암호화 안 됨), 앱의 1 Hz 연속 전송(순번 누락), nav_status의 순번 반향.

1. 기록을 켠다: `--purpose ble --scene indoor --minutes 5`.
2. 버튼을 길게 눌러 페어링 창을 연다(창 밖의 새 페어링은 거절한다). 폰에서 `CANE`에 연결·페어링(Just Works).
   본딩은 RAM에만 있어 지팡이 전원을 끄면 폰에서 "기기 지우기" 뒤 다시 페어링한다.
3. 앱이 nav_input(1 Hz)을 보내게 한다. 앱이 없으면 nRF Connect로 특성 `05930101-ce51-418b-ab31-b87f0401c57d`에
   `2A 06 80 02 01 E8 05 79 00 09 04 B7`을 몇 번 쓰고(이때는 순번이 같아 리포트의 순번 누락은 뜻이 없다),
   `05930102-…` notify의 마지막 바이트가 `B7`인지 본다. metrics(`05930203-…`) 읽기 값을 캡처해 둔다(MTU 247이 아니면 잘린다).
4. 앱 기록(nav_status 순번 반향)이 있으면 함께 올린다.

T1-4.9(BLE 차단 시간)는 부하 6가지 측정 절차의 원문이 이 저장소에 없다. 할 때 원본 쪽에서 절차를 받는다.

### 4.5 포인터 (T1-4.2–4.7, 영점을 넣은 다음 펌웨어를 받은 뒤)

포인터 명령은 F3 길찾기가 낸다. 폰 앱(또는 nRF Connect, §4.4)이 nav_input을 보내야 목표가 생긴다.
각 기록은 2–5분, 목적을 하나씩 준다.

| 목적 | 할 일 |
| --- | --- |
| `ptr` | 앱에서 목표 방위를 바꿔 가며 포인터가 10번 이상 움직이게 한다(멈췄다가 다시) |
| `ptr_stall` | 포인터가 움직이는 동안 손으로 축을 꽉 잡는다(3번). 걸림 진동·FAULT 0x0B가 나야 한다. 그 뒤 포인터는 그 전원 켜짐 동안 쓰지 않는다 |
| `ptr_slip` | 포인터가 멈춰 있을 때 손가락으로 20° 넘게 밀고 몇 초 뒤 뗀다(5번). 누르는 동안 맞서 돌면 안 되고, 떼면 다시 맞춰야 한다 |
| `ptr_behind` | 목표를 지팡이 뒤쪽(± 150°–180°)에 두고 1분. 포인터가 한쪽 끝에 붙어 있어야 한다(좌우로 오가면 FAIL) |

역구동·백래시(T1-4.5)는 토크 게이지로 재서 NOTES.md에.

### 4.6 F2 카메라 (T1-1.20, T1-1.21, T3-2.12)

`docs/f2real_measure.md`(Pi 준비, 손으로 든 촬영, 지그, 보정, 지그 정지 촬영, Pi 위 시간). 결과 JSON Lines와 측정 원본을 올린다.

### 4.7 Pi와 측정 (T1-4.10–4.12, T1-3.2–3.4)

**Pi 없이(T1-4.12).** `docs/test1_bench.md` §9: PC + 3.3 V USB-UART를 Pi 자리에(TX → GP1, RX → GP0, GND, DTR → GP14, RTS → GP15).

```bash
cd host
python -m s1.capture --port COM5 --purpose tmo --scene indoor --power usb --vbus connected --minutes 10   # 창 하나
python -m pisim --port COM7 --mode normal                                                           # 창 둘
```

흉내를 띄운 뒤 Pico 버튼을 짧게 눌러 측정을 시작한다. `--mode`를 바꿔 가며 같은 기록에 한 번씩:
`normal`, `no_ready`, `no_alive`, `no_pulse`, `no_result`, `no_ack`, `fail`, `status=1` … `status=7`, `halt_hang`.
흉내 창의 출력(시각별 사건)을 복사해 `pisim_<mode>.txt`로 함께 올린다. 측정 사이에 Pi 흉내를 껐다 켜도 된다
(`no_ready`·`no_alive` 뒤에는 Pico가 2 s 뒤 다시 켜려 하고, 두 번째도 실패하면 그 전원 켜짐 동안 측정이 비가용이다: Pico를 다시 켠다).

**Pi와(T1-4.11, T1-3.3).** `pi/system/README.md`대로 Pi를 설치·배선한다(보정 파일은 `docs/f2real_measure.md` 단계 2).
목적 `meas`로 기록을 켜고 지그 앞에서 측정 버튼을 10번 이상 누른다(누를 때 Pico를 움직이지 않는다). Pi의 `/data/f2meas` 아래
측정 원본 폴더도 함께 올린다(크면 §5의 큰 파일).

**I17 실기(T1-4.10, 영점 뒤).** 목적 `i17`. 측정 버튼을 누르고 Pi가 켜지는 동안(약 25 s)과 측정 중에 앱에서 목표 방위를 2–3번 바꾼다.
포인터는 그동안 움직이지 않고, 측정이 끝난 뒤 한 번만 움직여야 한다.

**측정(T1-3.2·3.4).** 버스 끝 전압(측정 중 ≥ 4.75 V)을 전압계로, Pi 강제 차단 100회(전원을 갑자기 끊고 다시 켜서 서비스가
READY를 내는지)를 세어 NOTES.md에.

### 4.8 재생 (T3-3.2, T3-4.1)

`cane_fw_replay.uf2`(판정 시작 전에 기록 포트를 기다리고 DECISION 레코드를 낸다)를 굽고, **기록기를 먼저 켠 뒤** Pico를 켠다.
아무 기록(예: 5분 보행)이나 남기고 `python host/compare.py <로그>.bin`(종료 코드 0 일치, 1 불일치, 3 초기화부터가 아님)을 돌려
그 출력을 함께 올린다. `build/host`가 필요하다(§0의 5).

### 4.9 포인터 듀티 (T2-4.5), F3 정확도 (T3-2.11) — 영점을 넣은 다음 펌웨어를 받은 뒤

앱으로 길안내를 켜고 걸으며 목적 `v0`로 기록한다. F3 정확도는 **방위를 아는 직진 길**(지도로 잰 보도 방위)을 1분 넘게 곧게 걷는다.
걷기 시작·끝 시각(Pico 시각, 기록기 출력이나 버튼 누름으로 표시)과 길 방위를 `truth.json`으로:

```json
{"segments": [{"t0_s": 120.0, "t1_s": 185.0, "bearing_deg": 87.5, "note": "학교 앞 보도 동쪽"}]}
```

`python -m s1.f3acc ../data/s1/<로그>.bin --truth truth.json --json f3acc.json`을 돌리고 `truth.json`·`f3acc.json`을 함께 올린다.

### 4.10 셀 1시간 (T2-4.9)

셀 전원으로 1시간 넘게. `--purpose cell1h --power cell --vbus cut`(USB 케이블의 VBUS를 끊은 연결) 또는 1시간 뒤 늦게 연결.

## 5. 결과 올리기

기록이 끝나면 저장소 폴더에서:

```bash
python tools/pack_results.py --name 2026-11-25_bench1 --notes "센서 벤치, 실내 책상, USB 허브 없음"
```

- `data/s1/manifest.json`의 기록(다른 폴더면 `--manifest data/s1_act/manifest.json`, 여러 번 줘도 된다)으로 시험 1·2 리포트를 만들고,
  `submissions/<이름>/`에 리포트(`report.md`·`report.json`), 매니페스트, 기록 목록(크기·SHA-256), NOTES.md 틀을 둔다.
- 작은 기록(25 MB 이하)은 `submissions/<이름>/logs/`에 그대로 넣는다. 큰 기록은 `build/submissions/<이름>_logs.zip`으로 묶고,
  `gh`(GitHub CLI)가 있으면 `--upload`로 릴리스 `results-<이름>`에 올린다. 없으면 GitHub 웹의 Releases → "Draft a new release"에서
  태그 `results-<이름>`으로 그 zip을 올린다(`submissions/<이름>/LOGS.md`에 할 일이 적힌다).
- `--extra 파일…`로 pisim 출력, truth.json, f3acc.json, 앱 기록, 사진을 함께 넣는다.
- **NOTES.md를 채운다**: 날짜, PC, 펌웨어 릴리스, 배선·센서 장착, 측정값(전압·토크 등), 기록 중 일어난 일과 시각, 이상했던 것.
- 그리고
  ```bash
  git add submissions/2026-11-25_bench1
  git commit -m "시험 결과: 2026-11-25 센서 벤치"
  git push
  ```

원본 쪽은 `submissions/`를 읽고(큰 기록은 릴리스에서 받는다) 판정·해석해 다음 릴리스와 이 README를 고친다.
`submissions/`는 저장소를 다시 만들어도 지우지 않는다.

## 6. 알려진 제한

- 모두 실기 미검증이다. 판정이 FAIL이어도 기록은 그대로 올린다(가장 아래 실패 층이 문제 위치다, `docs/verification.md` §1).
- Pi 측정 계산은 지그 경로다(보정 파일의 중력, 위 카메라 높이 `CAM.H_U`, 바닥 σ `PI.FLOOR_SIGMA`). Pico가 보낸 자세는 아직 쓰지 않는다.
- 비교 단계(기준 계단 대비)는 Reference 서비스가 아직 없어 늘 "비교 없음"이다.
- 진동 부호표의 칸 타이밍·길이(`VIB.SLOT`·`VIB.CODE_LEN`)는 임시값이다.
- VERIFY가 남은 하드웨어 세부: Pi gpio-poweroff 극성(GPIO24), USB-UART DTR·RTS 극성, 촬영 펄스 누락, MG996R이 펄스를 끊으면 힘을 놓는지,
  AS5600 레지스터, 광고 간격.
