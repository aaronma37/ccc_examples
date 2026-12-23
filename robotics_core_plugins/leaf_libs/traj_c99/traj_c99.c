#include "traj_c99.h"

#include <math.h>
#include <stdint.h>

static const float kMinDuration = 1.0e-5f;

static float cube_root_positive(float x) {
    if (x <= 0.0f) return 0.0f;
    union { float f; uint32_t u; } upper = {x < 1.0f ? 1.0f : x};
    uint32_t lo = 0u;
    uint32_t hi = upper.u;
    while (lo < hi) {
        uint32_t mid = lo + (hi - lo + 1u) / 2u;
        union { float f; uint32_t u; } candidate = { .u = mid };
        float cube = candidate.f * candidate.f * candidate.f;
        if (cube <= x) lo = mid;
        else hi = mid - 1u;
    }
    union { float f; uint32_t u; } result = { .u = lo };
    return result.f;
}

float traj_quintic_required_duration(float distance, float max_vel, float max_accel, float max_jerk) {
    if (!isfinite(distance) || !isfinite(max_vel) || !isfinite(max_accel) || !isfinite(max_jerk)) {
        return 0.0f;
    }
    distance = fabsf(distance);
    if (distance <= 1.0e-12f) return kMinDuration;

    float duration = kMinDuration;
    if (max_vel > 0.0f) {
        float need = 1.875f * distance / max_vel;
        if (need > duration) duration = need;
    }
    if (max_accel > 0.0f) {
        float need = sqrtf(5.773502692f * distance / max_accel);
        if (need > duration) duration = need;
    }
    if (max_jerk > 0.0f) {
        float need = cube_root_positive(60.0f * distance / max_jerk);
        if (need > duration) duration = need;
    }
    return duration;
}

int traj_quintic_plan(TrajQuinticSegment* segment, float start_pos, float end_pos, float duration_s) {
    if (!segment) return 0;
    segment->start_pos = 0.0f;
    segment->delta_pos = 0.0f;
    segment->duration_s = 0.0f;
    segment->valid = 0u;
    if (!isfinite(start_pos) || !isfinite(end_pos) || !isfinite(duration_s) || duration_s < kMinDuration) return 0;

    segment->start_pos = start_pos;
    segment->delta_pos = end_pos - start_pos;
    segment->duration_s = duration_s;
    segment->valid = 1u;
    return 1;
}

TrajQuinticSample traj_quintic_sample(const TrajQuinticSegment* segment, float t_s) {
    TrajQuinticSample sample = {0.0f, 0.0f, 0.0f, 0.0f, 1u};
    if (!segment || !segment->valid || !isfinite(t_s)) return sample;

    if (t_s <= 0.0f) {
        sample.pos = segment->start_pos;
        sample.finished = t_s < 0.0f ? 1u : 0u;
        return sample;
    }
    if (t_s >= segment->duration_s) {
        sample.pos = segment->start_pos + segment->delta_pos;
        return sample;
    }

    const float inv_t = 1.0f / segment->duration_s;
    const float u = t_s * inv_t;
    const float u2 = u * u;
    const float u3 = u2 * u;
    const float u4 = u3 * u;
    const float u5 = u4 * u;
    const float scale = segment->delta_pos;
    sample.pos = segment->start_pos + scale * (10.0f * u3 - 15.0f * u4 + 6.0f * u5);
    sample.vel = scale * (30.0f * u2 - 60.0f * u3 + 30.0f * u4) * inv_t;
    sample.accel = scale * (60.0f * u - 180.0f * u2 + 120.0f * u3) * inv_t * inv_t;
    sample.jerk = scale * (60.0f - 360.0f * u + 360.0f * u2) * inv_t * inv_t * inv_t;
    sample.finished = 0u;
    return sample;
}
