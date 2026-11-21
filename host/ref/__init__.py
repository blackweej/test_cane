"""S2 기준 구현 (명세 §12.1–§12.2). 식에서 직접 쓴 Python(numpy, float64) 구현이다. C 코드를 보지 않고 썼다.

상태: **S2 선행, 실데이터 미검증** (옛 CLAUDE.md "Pico 도착 전 예외", 2026-11-03. 지금 번호는 시험 3 T3-1.1–1.4, docs/verification.md).
  - 범위는 식 5-1–5-9(ground_est, classify)와 6-1–6-3a(F1 표본 양성·유지 시간)뿐이다.
  - 정답을 아는 합성 데이터(host/ref/synth.py)로만 시험했다. V1·V3 등 S2 통과 조건은 하나도 돌리지 않았다.
  - 로그 입력부는 없다. S1 로그 형식이 확정되면 `from_log.py`를 더해 레코드를 아래 입력 형식으로 바꾼다.

수치는 생성 파일 host/cane_log/params.py에서만 온다(CLAUDE.md 규칙 2). 함수·클래스는 `P` 인자로 Params를 받으므로,
실측 뒤 레지스트리를 고치고 `python tools/gen_params.py`를 돌리면 기준 구현도 그 값을 따른다. 비교 실험에서
값 하나만 바꿔 보려면 `dataclasses.replace(params, GND_LAMBDA_US=...)`를 넘긴다(레지스트리는 그대로).

실측 연결 지점 (로그 어댑터가 만들 것)
  - `ground_est.Sample`: 광선 하나. 원점 t, 방향 u({W}), 거리 r(무효면 None), 거리 표준편차 sigma_r.
    아래 초음파는 sigma_r = P.US_SIGMA_R_SI, ToF는 존 sigma 필드(TOF.SIGMA_FIELD가 없으므로 §5.6 "M8 전에는 필드 그대로").
    u, t는 `geom.ray_world(q, e_body, t_body)`로 만든다(§3.3 4단계). q는 align이 보간한 자세(ALIGN 레코드 따름).
  - 거리 사건 하나 = `GroundEst.begin()` → 표본마다 `judge()` → 지면 토큰만 `add()` → `solve()` (§3.3, I3).
  - epoch가 바뀌면 사건 처리 전에 `rotate(q_C)` (식 5-7, I10).
  - 망각은 사건당 λ(레지스트리)와 경과 시간 λ = exp(−Δt/τ_w)(`lambda_elapsed`) 둘 다 받는다(§5.6 [미결: v2 §6.2] 비교용).
"""
