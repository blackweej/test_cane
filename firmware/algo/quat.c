#include "quat.h"

#include "algo_assert.h"
#include "algo_ram.h"
#include "mathx.h"

quatf ALGO_RAM(q_mul)(quatf a, quatf b) {
    quatf r;
    r.w = a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z;
    r.x = a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y;
    r.y = a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x;
    r.z = a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w;
    return r;
}

quatf ALGO_RAM(q_normalize)(quatf q) {
    float n2 = q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z;
    ALGO_ASSERT(n2 > 0.0f);
    float inv = 1.0f / mx_sqrtf(n2);
    quatf r = {q.w * inv, q.x * inv, q.y * inv, q.z * inv};
    return r;
}

void ALGO_RAM(q_rotate)(quatf q, const float v[3], float out[3]) {
    float tx = 2.0f * (q.y * v[2] - q.z * v[1]);
    float ty = 2.0f * (q.z * v[0] - q.x * v[2]);
    float tz = 2.0f * (q.x * v[1] - q.y * v[0]);
    out[0] = v[0] + q.w * tx + (q.y * tz - q.z * ty);
    out[1] = v[1] + q.w * ty + (q.z * tx - q.x * tz);
    out[2] = v[2] + q.w * tz + (q.x * ty - q.y * tx);
}

/* (식 4-2) φ = (ω̃ − b̂_g) Δt, θ² = φ·φ, δq = (c, s·φ), q ← normalize(q ⊗ δq) */
quatf ALGO_RAM(q_propagate)(quatf q, const float omega[3], const float bias[3], float dt) {
    float px = (omega[0] - bias[0]) * dt;
    float py = (omega[1] - bias[1]) * dt;
    float pz = (omega[2] - bias[2]) * dt;
    float c, s;
    mx_qexp_cs(px * px + py * py + pz * pz, &c, &s);
    quatf dq = {c, s * px, s * py, s * pz};
    return q_normalize(q_mul(q, dq));
}
