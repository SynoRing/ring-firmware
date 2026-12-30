#include "touch_tracker.h"

bool touch_config_valid(const struct touch_config *c)
{
    if (!(c->noise_floor < c->hold_threshold &&
          c->hold_threshold < c->enter_threshold && c->enter_threshold <= 255 &&
          c->hold_threshold >= 1 && c->release_ms <= 250 && c->sensitivity <= 3)) {
        return false;
    }
    for (int i = 0; i < TOUCH_ELECTRODES; i++) {
        int chip = (int)c->sensitivity + c->electrode_offset[i];
        if (chip < 0 || chip > 3 || c->electrode_gain[i] < TOUCH_GAIN_MIN ||
            c->electrode_gain[i] > TOUCH_GAIN_MAX) {
            return false;
        }
    }
    return true;
}

void touch_tracker_update(struct touch_tracker *t, const int16_t s[6],
                          bool valid, uint32_t now_ms)
{
    static const struct touch_config defaults = TOUCH_CONFIG_DEFAULT;
    touch_tracker_update_config(t, s, valid, now_ms, &defaults);
}

void touch_tracker_update_config(struct touch_tracker *t, const int16_t raw[6],
                                 bool valid, uint32_t now_ms, const struct touch_config *c)
{
    /* Everything below works on the scaled counts, so a weak electrode that
     * was given a gain reaches the thresholds and pulls the centroid like a
     * strong one. At 100 % the scaled value is the raw one. */
    int32_t s[TOUCH_ELECTRODES] = {0};
    if (valid) {
        for (int i = 0; i < TOUCH_ELECTRODES; i++) {
            s[i] = (int32_t)raw[i] * c->electrode_gain[i] / 100;
        }
    }
    int peak = 0;
    int strongest = 0;
    if (valid) {
        for (int i = 0; i < 6; i++) {
            if (s[i] > peak) { peak = s[i]; strongest = i; }
        }
    }
    if ((uint32_t)peak < (t->active ? c->hold_threshold : c->enter_threshold)) {
        if (t->active && !t->releasing) {
            t->releasing = true;
            t->release_at = now_ms;
        }
        if (t->releasing && (uint32_t)(now_ms - t->release_at) >= c->release_ms) {
            t->active = false;
            t->releasing = false;
        }
        if (!t->active) t->position = -1;
        return;
    }

    /* Use the contiguous footprint containing the strongest electrode. Subtract
     * the floor before weighting: crossing 50 must not add 51 counts at once.
     * Keep all connected neighbours, including wide thumb footprints, instead
     * of switching between arbitrary three-electrode windows at a flat peak. */
    int left = strongest, right = strongest;
    while (left > 0 && s[left - 1] > (int32_t)c->noise_floor) left--;
    while (right < 5 && s[right + 1] > (int32_t)c->noise_floor) right++;
    int32_t sum = 0, moment = 0;
    for (int i = left; i <= right; i++) {
        int32_t weight = s[i] - (int32_t)c->noise_floor;
        sum += weight;
        moment += i * weight;
    }
    t->position = (moment * 200 + sum / 2) / sum;
    t->active = true;
    t->releasing = false;
}
