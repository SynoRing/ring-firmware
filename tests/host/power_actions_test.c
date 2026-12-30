#include "power_fake.h"
#include "power_diagnostics.h"
#include <setjmp.h>
#include <stdio.h>
#include <string.h>
#define ARG_UNUSED(x) ((void)(x))
#define K_MSEC(x) (x)
#define SYS_REBOOT_COLD 0
#define POWER_RESETREAS_OFF_Msk (1U << 16)
#define NRF_GPIO_PIN_PULLUP 0
#define NRF_GPIO_PIN_NOPULL 0
#define NRF_GPIO_PIN_SENSE_LOW 1
#define NRF_GPIO_PIN_SENSE_HIGH 2
#define NRF_GPIO_PIN_NOSENSE 0
typedef int atomic_t;
static void atomic_set(atomic_t *a, int n) { *a = n; }
static int atomic_get(atomic_t *a) { return *a; }
static void atomic_clear(atomic_t *a) { *a = 0; }
static bool atomic_cas(atomic_t *a, int old, int next)
{ if (*a != old) return false; *a = next; return true; }
static int64_t k_uptime_get(void) { return 1000; }
struct k_work { int unused; };
#define K_WORK_DELAYABLE_DEFINE(name, handler) struct k_work name
static void k_work_reschedule(struct k_work *w, int timeout) { (void)w; (void)timeout; }
static int touch_pin = 1, motion_pin, sensor_error, pmic_error, bt_error, save_error;
static unsigned saves, records;
static bool vin = true, available = true, return_handoff;
static bool quiesced;
static synoring_PowerAction recorded_action[16];
static synoring_PowerActionOutcome recorded_outcome[16];
static int recorded_error[16];
static synoring_BootDiagnostics captured;
static jmp_buf handoff;
static int nrf_gpio_pin_read(unsigned pin) { return pin == 5 ? touch_pin : motion_pin; }
static void nrf_gpio_cfg_sense_input(unsigned pin, int pull, int sense)
{ (void)pin; (void)pull; (void)sense; }
static void sys_reboot(int type) { (void)type; if (!return_handoff) longjmp(handoff, 1); }
static void sys_poweroff(void) { if (!return_handoff) longjmp(handoff, 1); }
static int bt_disable(void) { return bt_error; }
#include "../../src/power.c"

struct k_mutex stream_lock;
void power_diagnostics_action(synoring_PowerAction a, synoring_PowerActionOutcome o, int e)
{
    assert(records < 16); recorded_action[records] = a;
    recorded_outcome[records] = o; recorded_error[records++] = e;
}
void power_diagnostics_boot_get(synoring_BootDiagnostics *out) { *out = captured; }
void power_diagnostics_quiesce(bool enabled) { quiesced = enabled; }
int settings_save_one(const char *key, const void *value, size_t len)
{
    assert(!strcmp(key, "ring/power/last") && len == sizeof(action) && *(const synoring_PowerAction *)value == action);
    ++saves; return save_error;
}
bool pmic_vin_present(void) { return vin; }
bool pmic_available(void) { return available; }
int pmic_enter_ship(void) { return pmic_error; }
int pmic_hw_reset(void) { return pmic_error; }
int stream_start(bool enabled) { (void)enabled; return 0; }
int imu_wake_on_motion(bool enabled) { (void)enabled; return sensor_error; }
int touch_low_power(bool enabled) { (void)enabled; return sensor_error; }
bool imu_motion_pending(void) { return false; }
bool ble_connected(void) { return false; }
static void reset(void)
{
    policy = (synoring_SetPowerPolicy){600, true, false, true};
    state = (synoring_PowerState){0}; pending = initialized = suspending = false;
    records = saves = 0; touch_pin = 1; motion_pin = 0;
    sensor_error = pmic_error = bt_error = save_error = 0;
    vin = available = true; return_handoff = false;
    quiesced = false;
}
static void expect_last(unsigned outcome, int error)
{
    assert(records && recorded_outcome[records - 1] == outcome && recorded_error[records - 1] == error);
    if (outcome != 2) for (unsigned i = 0; i < records; ++i) assert(recorded_outcome[i] != 2);
}
int main(void)
{
    reset(); assert(load_setting("unknown", 0, NULL, NULL) == -ENOENT);
    policy.wake_on_touch = false;
    assert(power_prepare(synoring_PowerAction_POWER_STANDBY) == -EINVAL);
    expect_last(3, -EINVAL); assert(!saves);
    reset(); assert(!power_prepare(synoring_PowerAction_POWER_STANDBY));
    touch_pin = 0; execute(NULL); expect_last(4, 0);
    assert(!saves && !pending && !suspending && !state.has_last_off && !quiesced);
    reset(); assert(!power_prepare(synoring_PowerAction_POWER_STANDBY));
    sensor_error = -EIO; execute(NULL); expect_last(3, -EIO); assert(!saves);
    reset(); assert(!power_prepare(synoring_PowerAction_POWER_STANDBY));
    if (!setjmp(handoff)) { execute(NULL); assert(false); }
    expect_last(1, 0); assert(saves == 1 && quiesced); /* OFF handoff != COMPLETED */
    reset(); assert(!power_prepare(synoring_PowerAction_POWER_REBOOT_SOFT));
    if (!setjmp(handoff)) { execute(NULL); assert(false); }
    expect_last(1, 0);
    reset(); assert(!power_prepare(synoring_PowerAction_POWER_REBOOT_SOFT));
    return_handoff = true; execute(NULL); expect_last(3, -EIO);
    reset(); assert(!power_prepare(synoring_PowerAction_POWER_SHIP));
    execute(NULL); expect_last(2, 0); /* PMIC write returned success, physical off unproved */
    reset(); assert(!power_prepare(synoring_PowerAction_POWER_REBOOT_HARD));
    pmic_error = -EIO; execute(NULL); expect_last(3, -EIO);
    reset(); vin = false; assert(power_prepare(synoring_PowerAction_POWER_SHIP) == -ENOTSUP);
    expect_last(3, -ENOTSUP); assert(!saves);
    reset(); assert(!power_prepare(synoring_PowerAction_POWER_SHIP));
    save_error = -ENOSPC; execute(NULL); expect_last(3, -ENOSPC);
    reset(); assert(!power_prepare(synoring_PowerAction_POWER_SHIP));
    assert(power_prepare(synoring_PowerAction_POWER_STANDBY) == -EBUSY);
    execute(NULL); expect_last(2, 0); assert(recorded_action[records - 1] == synoring_PowerAction_POWER_SHIP);
    reset(); captured = (synoring_BootDiagnostics){0};
    power_boot_reason(POWER_RESETREAS_OFF_Msk); assert(state.wake_reason == synoring_WakeReason_WAKE_UNKNOWN);
    captured.gpio_latch_valid_mask = 1; captured.gpio_latch_p0 = BIT(5);
    power_boot_reason(POWER_RESETREAS_OFF_Msk); assert(state.wake_reason == synoring_WakeReason_WAKE_TOUCH);
    puts("PASS: production requested/failed/cancelled/handoff outcomes and saved boot latch");
    return 0;
}
