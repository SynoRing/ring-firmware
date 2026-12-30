#ifndef SYNORING_DEVCLOCK_H_
#define SYNORING_DEVCLOCK_H_
#include <stdint.h>
/* Monotonic time from the nRF system timer (the GRTC on the nRF54L), also
 * callable from GPIO and GATT callbacks. */
uint64_t devclock_us(void);
void devclock_init(void);
uint64_t devclock_boot_id(void);
#endif
