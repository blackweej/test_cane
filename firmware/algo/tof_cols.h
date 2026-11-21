/* ToF 열 단면 (명세 §6.2 tof_cols, 0–4단계). ToF 프레임마다 한 번, 같은 프레임의 judge 결과로 계산하는 순수 함수.
 * f4_pipe(ASC 열 제외, FR-F4-02)와 f2_pipe(프레임 판정)가 같은 결과를 읽는다. 순수 C11(규칙 13), 코어1.
 *
 *  0. 세계 좌표 열 묶기 [제안, v2 §5.2]: 존 표본의 세계 좌우 위치(스윕 진행 방위 θ_center에 수직인 축)를 F2.COL_BIN 띠로.
 *     지면 예상 존 = 지면 예상 거리 r̂ ≤ TOF.RANGE_MAX인 존(v2 §3.4).
 *  1. 기준 이동(SHIFT): 지면 예상 유효 존 z의 중앙값 z̄. F2.SHIFT_FRAC 이상이 |z − z̄| ≤ F2.G_Z이고 |z̄| > F2.G_Z면 SHIFT.
 *  2. 단면: 열마다 유효 존을 x 순으로. 지면 예상 존의 유효 비율 < F2.COL_VALID_MIN이면 그 열은 무효.
 *  3. 무리턴 낙차: 가까운 행이 GROUND이고 더 먼 행이 리턴 없음이면(그 행의 r̂ ≤ TOF.RANGE_MAX) FAR로 본다. F2 비가용 중에는 끈다.
 *  4. 열 분류 [임시: 구조v3 대조] §6.2 표의 임시 규칙. 우선 DESC → DROP → ASC → OBJ → FLAT. */
#ifndef CANE_ALGO_TOF_COLS_H
#define CANE_ALGO_TOF_COLS_H

#include <stdint.h>

#include "classify.h"

#define TC_GRID 8          /* VL53L8CX 8×8(배열 크기) */
#define TC_ZONES 64
#define TC_COLS_MAX 32     /* 띠 수 상한(배열 크기) */
#define TC_NONE 255

typedef enum { TC_FLAT = 0, TC_OBJ = 1, TC_ASC = 2, TC_DROP = 3, TC_DESC = 4 } tc_cls_t;

typedef struct {
    int16_t band;      /* 띠 번호(θ_center 오른쪽이 +) */
    uint8_t valid;     /* 열 유효(2단계) */
    uint8_t cls;       /* tc_cls_t (무효 열은 TC_FLAT) */
    float x_e;         /* 가장자리: 처음 GROUND가 아닌 존의 x [m] */
    float depth;       /* FAR 존 z 중앙값의 부호를 뒤집은 값 [m]. 측정 FAR가 없고 무리턴뿐이면 GND.Z_D [해석] */
} tc_col_t;

typedef struct {
    uint8_t shift;                 /* 1단계 SHIFT 프레임(열 분류를 하지 않음) */
    uint8_t n_cols;
    tc_col_t col[TC_COLS_MAX];     /* 띠 번호 오름차순 */
    uint8_t zone_col[TC_ZONES];    /* 존이 든 열(col 인덱스), TC_NONE = 없음 */
    uint8_t zone_asc[TC_ZONES];    /* 존의 열이 ASC(F1에서 뺀다) */
    uint8_t n_expect, n_expect_valid;   /* 지면 예상 존 수, 그중 유효 (가용성 8단계) */
} tc_frame_t;

/* {T}(+y 보어사이트, +x 오른쪽, +z 위) 존 방향. 존 번호 = 행 × 8 + 열, 행 0이 아래, 열 0이 왼쪽.
 * `[임시: TOF.ZONE_DIR = uniform_grid]` FOV를 8등분한 각 격자 중심(host/ref/synth.tof_zone_dirs_uniform과 같다).
 * VERIFY: VL53L8CX 존 번호와 실제 방향(데이터시트·UM), 장착 방향 */
void tc_zone_dir(int zone, float d[3]);

/* m: 판정 평면(F2는 ToF 추정기), s·o: 존 64개 표본과 judge 결과, theta: 스윕 진행 방위 θ_center [rad],
 * noreturn_ok: 무리턴 낙차 해석을 켬(F2 가용일 때만) */
void tc_frame(const float m[3], const cl_sample_t s[TC_ZONES], const cl_out_t o[TC_ZONES], float theta, int noreturn_ok,
              tc_frame_t *out);

#endif
