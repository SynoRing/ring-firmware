#include "devclock.h"
#include <zephyr/kernel.h>
#if defined(CONFIG_NRF_GRTC_TIMER)
#include <zephyr/drivers/timer/nrf_grtc_timer.h>
#define timer_cycles()	z_nrf_grtc_timer_read()
#else
#include <zephyr/drivers/timer/nrf_rtc_timer.h>
#define timer_cycles()	z_nrf_rtc_timer_read()
#endif
#include <zephyr/random/random.h>

static uint64_t boot_id;

void devclock_init(void)
{
    do {
        sys_rand_get(&boot_id, sizeof(boot_id));
    } while (!boot_id);
}

uint64_t devclock_boot_id(void)
{
    return boot_id;
}

uint64_t devclock_us(void)
{
    /* The nRF system timer: the GRTC at 1 MHz on the nRF54L (the RTC timer on
     * SoCs without a GRTC). Its 64-bit cycle API extends hardware rollover
     * under the timer driver's lock, including in ISRs.
     * Do not use k_uptime_get(): it quantizes to scheduler ticks. */
    return k_cyc_to_us_floor64(timer_cycles());
}
