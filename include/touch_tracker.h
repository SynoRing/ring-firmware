#ifndef SYNORING_TOUCH_TRACKER_H_
#define SYNORING_TOUCH_TRACKER_H_
#include <stdbool.h>
#include <stdint.h>

struct touch_config {
    uint32_t enter_threshold;
    uint32_t hold_threshold;
    uint32_t noise_floor;
    uint32_t release_ms;
    uint32_t sensitivity; /* MBR3: 0=0.1, 1=0.2, 2=0.3, 3=0.4 pF/50 counts */
};
#define TOUCH_CONFIG_DEFAULT {180, 140, 50, 40, 1}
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
