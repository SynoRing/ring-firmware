#ifndef SYNORING_MOTION_GATE_H_
#define SYNORING_MOTION_GATE_H_
#include <stdbool.h>
#include <stdint.h>

/*
 * Motion gate for IMU streaming (CustomProfile.motion_gate_dps).
 *
 * While the gyro stays near its resting rate (the tracked gyro bias) for
 * MOTION_GATE_HOLD_US, full-rate batches are withheld and one averaged
 * "summary" sample is sent every MOTION_GATE_SUMMARY_US instead. It keeps the
 * link alive and still lets the host learn the gyro bias (averaging makes it
 * less noisy than raw samples). The first batch that moves is sent at once.
 *
 * Pure logic: no Zephyr or nanopb dependencies, so host tests can build it.
 */
#define MOTION_GATE_HOLD_US    500000U
#define MOTION_GATE_SUMMARY_US 250000U
/* Motion is a batch beyond FAST_FACTOR x the threshold, or a ~30 ms smoothed
 * rate beyond the threshold. The resting rate is the gyro bias, so it is
 * bounded: sustained slow rotation can never be learned as rest. */
#define MOTION_GATE_FAST_FACTOR 2.5f
#define MOTION_GATE_MAX_BIAS_DPS 5.0f

enum motion_gate_action {
    MOTION_GATE_PASS,     /* send the batch unchanged */
    MOTION_GATE_HOLD,     /* withhold it (accumulated for the next summary) */
    MOTION_GATE_SUMMARY,  /* withhold it and send the summary sample instead */
};

struct motion_gate {
    float threshold_lsb;  /* 0 disables the gate */
    float max_bias_lsb;
    float mean[3];        /* resting rate */
    float smooth[3];      /* batch means, smoothed over ~4 batches */
    bool mean_valid;
    bool still;
    uint64_t still_since_us;
    bool paused;
    int64_t sum[6];
    uint32_t count;
    uint64_t window_start_us;
};

/* Gyro sensitivity is 35 mdps/LSB per 1000 dps of full scale (LSM6DSV). */
void motion_gate_reset(struct motion_gate *g, uint32_t threshold_dps, uint32_t gyro_fs_dps);
/* Recommended threshold for pointing: 3 dps (sensor noise is ~0.34 dps after
 * smoothing; a hand held in the air trembles well above it). */
#define MOTION_GATE_DEFAULT_DPS 3U

/*
 * Evaluates one batch. samples[i] = {gx, gy, gz, ax, ay, az} in raw LSB,
 * sample i taken at t0_us + i * period_us. On MOTION_GATE_SUMMARY, summary
 * receives the averaged sample and *summary_us its (mid-window) time.
 */
enum motion_gate_action motion_gate_batch(struct motion_gate *g, const int32_t (*samples)[6],
                                          unsigned count, uint64_t t0_us, double period_us,
                                          int32_t summary[6], uint64_t *summary_us);

#endif
