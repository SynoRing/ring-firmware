#ifndef SYNORING_TOUCH_TRACKER_H_
#define SYNORING_TOUCH_TRACKER_H_
#include <stdbool.h>
#include <stdint.h>

#define TOUCH_ELECTRODES 6

struct touch_config {
    uint32_t enter_threshold;
    uint32_t hold_threshold;
    uint32_t noise_floor;
    uint32_t release_ms;
    uint32_t sensitivity; /* MBR3: 0=0.1, 1=0.2, 2=0.3, 3=0.4 pF/50 counts */
    /* Per electrode, in the order of the sensors[] passed to the tracker
     * (physical left->right). The chip setting of electrode i is
     * sensitivity + electrode_offset[i] and must stay within 0..3. */
    int8_t electrode_offset[TOUCH_ELECTRODES];
    /* Percent applied to that electrode's difference count before thresholds
     * and position; 100 leaves it unchanged. */
    uint16_t electrode_gain[TOUCH_ELECTRODES];
};
#define TOUCH_GAIN_MIN 25
#define TOUCH_GAIN_MAX 400
/* All electrodes alike: no offset, gain 100 %. */
#define TOUCH_CONFIG_UNIFORM(enter, hold, floor, release, sens) \
    {(enter), (hold), (floor), (release), (sens), {0, 0, 0, 0, 0, 0}, \
     {100, 100, 100, 100, 100, 100}}
#define TOUCH_CONFIG_DEFAULT TOUCH_CONFIG_UNIFORM(180, 140, 50, 40, 1)
bool touch_config_valid(const struct touch_config *config);

struct touch_tracker {
    bool active;
    bool releasing;
    uint32_t release_at;
    int32_t position;
};

/* now_ms is monotonic (unsigned subtraction also handles wraparound).
 * Invalid reads retain the last position only for the bounded release grace. */
void touch_tracker_update(struct touch_tracker *t, const int16_t sensors[6],
                          bool valid, uint32_t now_ms);
void touch_tracker_update_config(struct touch_tracker *t, const int16_t sensors[6],
                                 bool valid, uint32_t now_ms, const struct touch_config *config);
#endif
