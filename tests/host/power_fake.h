#ifndef POWER_FAKE_H
#define POWER_FAKE_H
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>
#include <errno.h>
#define BIT(n) (1U << (n))
#define MIN(a,b) ((a) < (b) ? (a) : (b))
#define K_FOREVER 0
struct k_mutex { unsigned depth; };
#define K_MUTEX_DEFINE(name) struct k_mutex name
static inline int k_mutex_lock(struct k_mutex *m, int timeout)
{ (void)timeout; assert(!m->depth); ++m->depth; return 0; }
static inline void k_mutex_unlock(struct k_mutex *m) { assert(m->depth == 1); --m->depth; }
struct device { int unused; };
extern struct device fake_device;
#define DT_NODELABEL(x) 0
#define DEVICE_DT_GET(x) (&fake_device)
bool device_is_ready(const struct device *d);
int i2c_reg_read_byte(const struct device *d, unsigned address, uint8_t reg, uint8_t *value);
int i2c_reg_write_byte(const struct device *d, unsigned address, uint8_t reg, uint8_t value);
int printk(const char *fmt, ...);
typedef int (*settings_read_cb)(void *, void *, size_t);
int settings_save_one(const char *name, const void *record, size_t size);
#define SETTINGS_STATIC_HANDLER_DEFINE(...)
#define SYS_INIT(...)
struct fake_power_regs { uint32_t RESETREAS; };
struct fake_gpio_regs { uint32_t LATCH; };
extern struct fake_power_regs fake_power;
extern struct fake_gpio_regs fake_p0, fake_p1;
#define NRF_POWER (&fake_power)
/* nrfx reset-reason helper, reduced to the fake register. */
static inline uint32_t nrfx_reset_reason_get(void) { return fake_power.RESETREAS; }
static inline void nrfx_reset_reason_clear(uint32_t mask) { fake_power.RESETREAS = mask; }
#define NRF_P0 (&fake_p0)
#ifndef TEST_NO_P1
#define NRF_P1 (&fake_p1)
#endif
#endif
