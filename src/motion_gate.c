#include "motion_gate.h"

#include <string.h>

void motion_gate_reset(struct motion_gate *g, uint32_t threshold_dps, uint32_t gyro_fs_dps)
{
    memset(g, 0, sizeof(*g));
    if (threshold_dps && gyro_fs_dps) {
        const float dps_per_lsb = (float)gyro_fs_dps * 35e-6f;
        g->threshold_lsb = (float)threshold_dps / dps_per_lsb;
        g->max_bias_lsb = MOTION_GATE_MAX_BIAS_DPS / dps_per_lsb;
    }
}

static float absf(float x) { return x < 0 ? -x : x; }
static float clampf(float x, float limit) { return x > limit ? limit : x < -limit ? -limit : x; }

enum motion_gate_action motion_gate_batch(struct motion_gate *g, const int32_t (*samples)[6],
                                          unsigned count, uint64_t t0_us, double period_us,
                                          int32_t summary[6], uint64_t *summary_us)
{
    if (g->threshold_lsb <= 0 || !count) return MOTION_GATE_PASS;

    /* Judge the batch mean: averaging lowers the noise, while motion (well
     * below the batch rate) survives. */
    float batch[3] = {0, 0, 0};
    for (unsigned i = 0; i < count; i++)
        for (unsigned k = 0; k < 3; k++) batch[k] += (float)samples[i][k];
    for (unsigned k = 0; k < 3; k++) batch[k] /= (float)count;

    if (!g->mean_valid) {
        /* The resting rate starts at zero, not at this batch: the first
         * batches after a stream starts carry the IMU start-up transient
         * (tens of dps on a resting ring). Starting from it would park the
         * rate at the bias bound and judge rest as motion for good; the true
         * bias (1-2 dps) is within the threshold of zero and is learned. */
        memcpy(g->smooth, batch, sizeof(g->smooth));
        g->mean_valid = true;
    }
    bool moving = false;
    for (unsigned k = 0; k < 3; k++) {
        g->smooth[k] += (batch[k] - g->smooth[k]) * 0.25f;
        if (absf(batch[k] - g->mean[k]) > g->threshold_lsb * MOTION_GATE_FAST_FACTOR ||
            absf(g->smooth[k] - g->mean[k]) > g->threshold_lsb) moving = true;
    }

    const uint64_t t_end = t0_us + (uint64_t)((count - 1) * period_us + 0.5);
    if (moving) {
        g->still = false;
        g->paused = false;
        g->count = 0;
        return MOTION_GATE_PASS;
    }
    /* Track the resting rate (gyro bias) slowly, only while not moving. */
    for (unsigned k = 0; k < 3; k++)
        g->mean[k] = clampf(g->mean[k] + (batch[k] - g->mean[k]) / 32.0f, g->max_bias_lsb);

    if (!g->still) {
        g->still = true;
        g->still_since_us = t0_us;
    }
    if (!g->paused) {
        if (t_end - g->still_since_us < MOTION_GATE_HOLD_US) return MOTION_GATE_PASS;
        g->paused = true;
        g->count = 0;
    }
    if (!g->count) {
        memset(g->sum, 0, sizeof(g->sum));
        g->window_start_us = t0_us;
    }
    for (unsigned i = 0; i < count; i++)
        for (unsigned k = 0; k < 6; k++) g->sum[k] += samples[i][k];
    g->count += count;
    if (t_end - g->window_start_us < MOTION_GATE_SUMMARY_US) return MOTION_GATE_HOLD;

    for (unsigned k = 0; k < 6; k++) {
        const int64_t s = g->sum[k], n = g->count;
        summary[k] = (int32_t)((s >= 0 ? s + n / 2 : s - n / 2) / n);
    }
    *summary_us = g->window_start_us + (t_end - g->window_start_us) / 2;
    g->count = 0;
    return MOTION_GATE_SUMMARY;
}
