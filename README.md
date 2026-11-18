# test_cane — 센서 시험용 추림

스마트 지팡이 저장소에서 **센서 시험(시험 1 센서 벤치, 시험 2 보행 기록)**에 필요한 부분만 떼어 낸 것이다(2026-11-17, 원본 브랜치 `s2-ref-ahead` 작업 폴더 기준).
2026-11-18에 원본 `2a804cf`의 같은 파일들로 맞췄다(로그 묵은 버퍼 수정 포함).
같은 날 검증을 시험 셋으로 바꿨다(원본 `docs/verification.md`). 옛 S1 조건 C1·C2는 시험 1, C3·C4는 시험 2 항목이 되었고, 리포트는 층마다 판정해 "가장 아래 실패 층"으로 문제 위치를 알린다.
펌웨어는 판정 없이 IMU·초음파 두 개·ToF의 원시 값을 USB CDC로 내보내고, `host/s1`이 그 기록을 읽어 분석한다.
2026-11-19에 시험 쪽 파일만 원본 `8d1663e`로 맞췄다(`host/s1/checks.py`, `host/tests/test_s1_report.py`, `docs/verification.md`). 펌웨어·레지스트리(v12)·로그 형식은 그대로라 지금 릴리스와 기록기가 그대로 맞는다. 시험 1에 T1-2.11(자세 지연 폐기율)이 생겼는데, 판정 경로가 있는 펌웨어(개발 세션 1 이후, CFG 펌웨어 판 11 이상)에서만 판정한다. 지금 릴리스(S1 로그 빌드, 펌웨어 판 1)의 기록에서는 "해당 없음"으로 나오고 시험 1 판정을 막지 않는다.

## 들어 있는 것

| 경로 | 내용 |
| --- | --- |
| `firmware/` | Pico 2 W 펌웨어 전체와 호스트 C 시험 |
| `params/` | 수치 레지스트리(`registry.yaml` v12). `f2_nosing_params.yaml`은 검사 도구가 읽어서 함께 둔다 |
| `tools/` | 상수 생성기(`gen_params.py`)와 빌드 전 검사 도구 |
| `host/cane_log/`, `host/s1/` | 로그 리더, 기록·분석·시험 리포트(`s1`은 옛 단계 번호) |
| `contract/` | 바이트 계약 기준 벡터(호스트 시험이 쓴다) |
| `docs/test1_bench.md` | 시험 1 절차: 센서를 하나씩 붙이는 순서, 1시간 기록 |
| `docs/verification.md` | 시험 셋의 항목 번호·기준·실패하면 볼 곳(시험 1·2·3 전체, 옛 번호 대응표) |

빠진 것: `host/ref`, `host/f2sim`, `pi/`, `results/`, 명세(`docs/firmware_spec.md`), `docs/dev_sessions.md`, `CLAUDE.md`. 문서와 주석이 "명세 §…", "CLAUDE.md"를 가리키는 곳은 원본 저장소를 본다.
원본과 다른 파일은 `pytest.ini`, `requirements.txt`(pi 관련 줄 제거)와 이 파일뿐이다.

## 빌드 없이 시험하기 (UF2 받기)

펌웨어를 직접 빌드하지 않아도 된다. 빌드된 `cane_fw.uf2`가 이 저장소의 Releases에 있다. 이 경우 필요한 것은 Python 3.11뿐이다.

1. **UF2 받기.** GitHub 저장소 오른쪽 "Releases"에서 **최신 릴리스(`s1-2026-11-18` 이후)**의 `cane_fw.uf2`를 내려받는다. 저장 위치는 어디든 된다(저장소 폴더에 넣는 파일이 아니다).
   `s1-2026-11-17` 릴리스는 포트를 열기 전 레코드를 버퍼에 쌓아 기록 앞에 공백·CRC 오류를 만든다. 그 펌웨어로 받은 기록은 판정에 쓰지 않는다.
   새 펌웨어인지는 분석 출력의 `S1STAT c` 줄에 `unconn=`이 있는지로 확인한다. 분석·리포트도 이 저장소의 최신 `host/s1`으로 돌린다(`git pull`).
2. **Pico에 올리기.** Pico의 BOOTSEL 버튼을 누른 채 USB를 꽂는다. PC에 `RP2350` 드라이브가 뜨면 `cane_fw.uf2`를 그 드라이브에 끌어다 놓는다. 드라이브가 저절로 사라지고 Pico가 다시 켜진다.
3. **포트 확인.** 장치 관리자의 "포트(COM & LPT)"에 새 COM 포트가 생긴다. 그 번호를 아래 `--port`에 쓴다.
4. **Python 준비.** 저장소 폴더에서 `python -m venv .venv` 다음 `.venv\Scripts\python -m pip install -r requirements.txt`.
5. **기록과 분석.** 아래 "시험 순서"의 명령을 `.venv\Scripts\python`으로 돌린다. 센서는 `docs/test1_bench.md` §4 순서대로 하나씩 붙인다. 기록기는 시작 1–2 s 안에 펌웨어 판을 확인해 옛 펌웨어면 멈추고, 끝나면 그 기록의 층 표를 찍는다.
6. **결과 보내기.** `data/` 폴더를 통째로 압축해 보낸다(`S1_*.bin`과 `manifest.json`). 이 폴더는 git에 올라가지 않는다. 기록기 끝 요약에서 FAIL이 난 번호(예: T1-0.5)와, 기록 중 사람이 지나간 시각 같은 메모도 함께 보낸다.

## 준비 (직접 빌드할 때)

- Python 3.11: `python -m venv .venv && .venv/Scripts/python -m pip install -r requirements.txt`
- 펌웨어: pico-sdk ≥ 2.0, arm-none-eabi-gcc, CMake, Ninja. 환경변수 `PICO_SDK_PATH`, `PICO_TOOLCHAIN_PATH`
- 호스트 C 시험: gcc 또는 clang
- 저장소와 툴체인은 영문 경로에 둔다. 저장소를 `build`라는 이름의 폴더 아래에 두면 검사 도구가 그 경로를 건너뛰어 I7 시험이 실패한다.

## 빌드와 시험

```bash
python tools/gen_params.py
cmake -S firmware -B build/fw -G Ninja -DPICO_BOARD=pico2_w -DPICO_PLATFORM=rp2350-arm-s \
      -DCANE_LOG=usb -DCANE_BLE_ARCH=poll -DCANE_FLASH_POLICY=idle_only
cmake --build build/fw -j                 # build/fw/cane_fw.uf2
cmake -S firmware -B build/host -G Ninja -DCANE_HOST=ON && cmake --build build/host && ctest --test-dir build/host
python -m pytest
```

## 시험 순서

`docs/test1_bench.md` §4대로 센서를 하나씩 붙여 확인한 뒤 §5의 1시간 기록으로 넘어간다. 리포트 읽는 법은 §6.

```bash
cd host
python -m s1.capture --port COM5 --scene bringup --power usb --vbus connected --minutes 1 --dir ../data/s1_bringup
python -m s1.analyze ../data/s1_bringup/<로그>.bin
```

1시간 기록(시험 1)과 리포트:

```bash
cd host
python -m s1.capture --port COM5 --purpose crc1h --purpose seq1h --scene indoor --power usb --vbus connected \
       --scene-down 0.9:1.1 --scene-up none --minutes 65
python -m s1.report --manifest ../data/s1/manifest.json --out ../results/s1/report.md --test 1
```
