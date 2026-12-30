#include "motion_gate.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

/* 240 Hz, batches of 2, 2000 dps full scale (70 mdps/LSB). */
#define PERIOD_US (1e6 / 240)
#define LSB_PER_DPS (1.0 / 0.07)

static uint64_t t_us;
static unsigned rng = 1;

static double noise(double sigma_dps)
{
    /* Sum of 12 uniforms: an approximately normal deviate. */
    double s = 0;
    for (int i = 0; i < 12; i++) {
        rng = rng * 1103515245u + 12345u;
        s += (rng >> 8) / (double)(1u << 24);
    }
    return (s - 6) * sigma_dps;
}

/* Feeds one batch with gyro = bias + rate(dps) + noise on x. */
static enum motion_gate_action feed(struct motion_gate *g, double rate_dps, int32_t summary[6],
                                    uint64_t *summary_us)
{
    int32_t samples[2][6];
    const double bias[3] = {0.78, 1.29, 0.51};
    for (int i = 0; i < 2; i++) {
        for (int k = 0; k < 3; k++)
            samples[i][k] = (int32_t)lround((bias[k] + (k == 0 ? rate_dps : 0) + noise(1.25)) * LSB_PER_DPS);
        samples[i][3] = 0; samples[i][4] = 8192; samples[i][5] = 0;
    }
    enum motion_gate_action a = motion_gate_batch(g, (const int32_t (*)[6])samples, 2, t_us, PERIOD_US,
                                                  summary, summary_us);
    t_us += (uint64_t)(2 * PERIOD_US);
    return a;
}

int main(void)
{
    struct motion_gate g;
    int32_t summary[6];
    uint64_t summary_us = 0;

    /* Disabled gate passes everything. */
    motion_gate_reset(&g, 0, 2000);
    t_us = 0;
    for (int i = 0; i < 500; i++) assert(feed(&g, 0, summary, &summary_us) == MOTION_GATE_PASS);

    /* Resting ring: passes for 0.5 s, then only a summary every 0.25 s. */
    motion_gate_reset(&g, MOTION_GATE_DEFAULT_DPS, 2000);
    t_us = 1000;
    unsigned passed = 0, summaries = 0, held = 0;
    uint64_t first_summary = 0, last_summary = 0;
    for (int i = 0; i < 120 * 5; i++) {  /* 5 s */
        switch (feed(&g, 0, summary, &summary_us)) {
        case MOTION_GATE_PASS: passed++; break;
        case MOTION_GATE_HOLD: held++; break;
        case MOTION_GATE_SUMMARY:
            if (!summaries) first_summary = summary_us;
            last_summary = summary_us;
            summaries++;
            /* Averaged gyro is the bias, within far less than the raw noise. */
            assert(fabs(summary[1] / LSB_PER_DPS - 1.29) < 0.6);  /* 60-sample mean: sigma ~0.16 dps */
            assert(summary[4] == 8192);
            break;
        }
    }
    printf("rest 5 s: %u passed, %u held, %u summaries\n", passed, held, summaries);
    assert(passed >= 59 && passed <= 62);          /* ~0.5 s at 120 batches/s */
    assert(summaries >= 17 && summaries <= 19);     /* 4.5 s / 0.25 s */
    assert(last_summary - first_summary > 3900000);

    /* The first moving batch passes at once, and so does the motion. */
    assert(feed(&g, 30, summary, &summary_us) == MOTION_GATE_PASS);
    for (int i = 0; i < 60; i++) assert(feed(&g, 30 + 10 * sin(i / 5.0), summary, &summary_us) == MOTION_GATE_PASS);

    /* Coming to rest again pauses after another ~0.5 s. */
    int first_hold = -1;
    for (int i = 0; i < 120; i++) {
        if (feed(&g, 0, summary, &summary_us) != MOTION_GATE_PASS && first_hold < 0) first_hold = i;
    }
    /* 0.5 s plus ~9 batches for the smoothed rate to decay below 3 dps. */
    assert(first_hold >= 58 && first_hold <= 75);

    /* A hand held in the air (10 Hz tremor, +-14 dps) never pauses. */
    motion_gate_reset(&g, MOTION_GATE_DEFAULT_DPS, 2000);
    t_us = 0;
    for (int i = 0; i < 600; i++) {
        double t = i * 2 * PERIOD_US / 1e6;
        assert(feed(&g, 14 * sin(2 * 3.14159265 * 10 * t), summary, &summary_us) == MOTION_GATE_PASS);
    }

    /* Sustained rotation from the very first sample is never taken for rest:
     * the resting rate is bounded to MOTION_GATE_MAX_BIAS_DPS, so anything
     * beyond that plus the threshold (~8 dps) is motion. Motion that starts
     * from rest is detected from 3 dps (below). */
    for (double rate = 9; rate <= 23; rate += 7) {
        motion_gate_reset(&g, MOTION_GATE_DEFAULT_DPS, 2000);
        t_us = 0;
        for (int i = 0; i < 600; i++) assert(feed(&g, rate, summary, &summary_us) == MOTION_GATE_PASS);
    }

    /* From rest, slow deliberate motion (5 dps) resumes streaming within
     * ~30 ms, and a flick (40 dps) on its first batch. */
    const double starts[2] = {5, 40};
    const int within[2] = {5, 1};
    for (int c = 0; c < 2; c++) {
        motion_gate_reset(&g, MOTION_GATE_DEFAULT_DPS, 2000);
        t_us = 0;
        for (int i = 0; i < 240; i++) feed(&g, 0, summary, &summary_us);
        assert(g.paused);
        int resumed = -1;
        for (int i = 0; i < 20 && resumed < 0; i++)
            if (feed(&g, starts[c], summary, &summary_us) == MOTION_GATE_PASS) resumed = i;
        printf("%.0f dps resumes after %d batch(es)\n", starts[c], resumed + 1);
        assert(resumed >= 0 && resumed < within[c]);
    }

    /* A stream start carries the IMU start-up transient (~35 ms of up to
     * 40 dps on a resting ring); rest must still pause afterwards. */
    motion_gate_reset(&g, MOTION_GATE_DEFAULT_DPS, 2000);
    t_us = 0;
    for (int i = 0; i < 4; i++) feed(&g, i % 2 ? -38 : 40, summary, &summary_us);
    for (int i = 0; i < 240; i++) feed(&g, 0, summary, &summary_us);
    assert(g.paused);

    printf("motion_gate_test: all passed\n");
    return 0;
}
