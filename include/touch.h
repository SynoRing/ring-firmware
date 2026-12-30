#ifndef SYNORING_TOUCH_H_
#define SYNORING_TOUCH_H_

#include <stdint.h>
#include <stdbool.h>
#include "touch_tracker.h"

int touch_init(void);
uint32_t touch_device_id(void);
int touch_low_power(bool wake_on_touch);
int touch_read(bool *active, int32_t *position, int16_t sensors[6]);
void touch_debug_dump(void);
void touch_debug_sample(void);
bool touch_get_config(struct touch_config *config);
/* Difference count at which the MBR3 asserts HI (worst enabled sensor). */
uint32_t touch_hw_threshold(void);
/* Success means applied and persisted; restored automatically by touch_init. */
int touch_set_config(const struct touch_config *config);
/* Resets the chip so it takes new baselines with the current settings; blocks
 * about 1.1 s. Keep the strip untouched meanwhile. -EIO: the chip did not
 * come back with its configuration (touch stays off until reboot). */
int touch_recalibrate(void);

#endif /* SYNORING_TOUCH_H_ */
