/* align (명세 §5.3). 설명은 align.h */
#include "align.h"

#include "core_shared.h"
#include "fw_time.h"
#include "params.h"

#define READ_TRIES 4   /* seqlock 다시 읽기 횟수 상한(코어0이 그 칸을 쓰는 중이면) */

typedef struct {
    uint64_t t;
    quatf q;
    uint16_t epoch;
} pose_t;

/* 칸 하나를 seqlock으로 읽는다(§3.2: lock이 짝수이고 읽기 전후 같을 때만). 반환 0 = 일관된 값을 못 읽음 */
static int read_entry(uint32_t idx, pose_t *out) {
    const pose_entry_t *e = &g_pose_ring.e[idx & (P_TIME_RING_LEN - 1u)];
    for (int k = 0; k < READ_TRIES; k++) {
        uint32_t l1 = e->lock;
        if (l1 & 1u) continue;
        fw_dmb();
        out->t = e->t_pico;
        out->q = e->q;
        out->epoch = e->epoch;
        fw_dmb();
        if (e->lock == l1) return 1;
    }
    return 0;
}

al_status_t al_pose_at(uint64_t t_s, quatf *q, uint16_t *epoch) {
    uint32_t w = g_pose_ring.widx;
    if (w == 0u) return AL_NOT_READY;
    uint32_t newest = w - 1u;
    /* 가장 오래된 칸: 코어0이 다음에 덮을 칸(w − RING_LEN)을 피해 두 칸 여유 */
    uint32_t span = w < (uint32_t)P_TIME_RING_LEN - 2u ? w : (uint32_t)P_TIME_RING_LEN - 2u;
    uint32_t oldest = w - span;
    pose_t pn, po;
    if (!read_entry(newest, &pn)) return AL_NOT_READY;
    if (pn.t < t_s) return AL_NOT_READY;   /* I4: 외삽하지 않는다 */
    if (!read_entry(oldest, &po)) return AL_DROPPED;
    if (po.t > t_s) return AL_DROPPED;     /* 너무 늦게 처리됨 */
    /* 이분 탐색: t[lo] ≤ t_s ≤ t[hi] */
    uint32_t lo = oldest, hi = newest;
    pose_t pl = po, ph = pn;
    while (hi - lo > 1u) {
        uint32_t mid = lo + (hi - lo) / 2u;
        pose_t pm;
        if (!read_entry(mid, &pm)) return AL_NOT_READY;
        if (pm.t <= t_s) {
            lo = mid;
            pl = pm;
        } else {
            hi = mid;
            ph = pm;
        }
    }
    if (pl.epoch != ph.epoch || ph.t == pl.t) {   /* epoch가 다르면 가까운 쪽 항목 그대로 */
        const pose_t *c = (t_s - pl.t <= ph.t - t_s) ? &pl : &ph;
        *q = c->q;
        *epoch = c->epoch;
        return AL_OK;
    }
    float a = (float)(uint32_t)(t_s - pl.t) / (float)(uint32_t)(ph.t - pl.t);   /* 이웃 표본 간격(µs)은 32비트 안 */
    quatf b = ph.q;
    if (pl.q.w * b.w + pl.q.x * b.x + pl.q.y * b.y + pl.q.z * b.z < 0.0f) {   /* 같은 반구로 */
        b.w = -b.w;
        b.x = -b.x;
        b.y = -b.y;
        b.z = -b.z;
    }
    quatf r = {pl.q.w + a * (b.w - pl.q.w), pl.q.x + a * (b.x - pl.q.x), pl.q.y + a * (b.y - pl.q.y),
               pl.q.z + a * (b.z - pl.q.z)};
    *q = q_normalize(r);
    *epoch = pl.epoch;
    return AL_OK;
}
