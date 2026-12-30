#include "power.h"
#include "pmic.h"
#include "power_diagnostics.h"
#include "imu.h"
#include "touch.h"
#include "stream_profile.h"
#include "ble_service.h"
#include <zephyr/kernel.h>
#include <zephyr/settings/settings.h>
#include <zephyr/sys/reboot.h>
#include <zephyr/sys/poweroff.h>
#include <zephyr/bluetooth/bluetooth.h>
#include <hal/nrf_gpio.h>
#include <helpers/nrfx_reset_reason.h>
#include <errno.h>
#include <string.h>

static synoring_SetPowerPolicy policy = {600, true, false, true};
static synoring_PowerState state;
static synoring_PowerAction action;
static atomic_t pending;
static bool initialized, suspending;
static atomic_t activity_seconds;

/* System OFF wake sources, from the board dts: touch HI (active low) and IMU
 * INT1 (active high). *_ABS is the absolute nrf_gpio pin number, *_PORT picks
 * the boot LATCH word (and its bit in gpio_latch_valid_mask). */
#define WAKE_PORT(node, prop)	DT_PROP(DT_GPIO_CTLR(node, prop), port)
#define WAKE_PIN(node, prop)	DT_GPIO_PIN(node, prop)
#define TOUCH_PORT	WAKE_PORT(DT_NODELABEL(touch), hi_gpios)
#define TOUCH_PIN	WAKE_PIN(DT_NODELABEL(touch), hi_gpios)
#define TOUCH_ABS	NRF_GPIO_PIN_MAP(TOUCH_PORT, TOUCH_PIN)
#define MOTION_PORT	WAKE_PORT(DT_NODELABEL(imu), irq_gpios)
#define MOTION_PIN	WAKE_PIN(DT_NODELABEL(imu), irq_gpios)
#define MOTION_ABS	NRF_GPIO_PIN_MAP(MOTION_PORT, MOTION_PIN)

static bool latched(const synoring_BootDiagnostics *d, unsigned port, unsigned pin)
{
    if (!(d->gpio_latch_valid_mask & BIT(port))) return false;
    return ((port ? d->gpio_latch_p1 : d->gpio_latch_p0) & BIT(pin)) != 0;
}

static int load_setting(const char *name, size_t len, settings_read_cb read_cb, void *arg)
{
    void *dest = NULL; size_t size = 0;
    if (!strcmp(name, "policy")) { dest = &policy; size = sizeof(policy); }
    if (!strcmp(name, "last")) { dest = &state.last_off_reason; size = sizeof(state.last_off_reason); }
    if (!dest) return -ENOENT;
    if (len != size) return -EINVAL;
    int rc = read_cb(arg, dest, size);
    if (rc == size && !strcmp(name, "last")) state.has_last_off = true;
    return rc == size ? 0 : -EIO;
}
SETTINGS_STATIC_HANDLER_DEFINE(ring_power, "ring/power", NULL, load_setting, NULL, NULL);

void power_boot_reason(uint32_t rr)
{
    if (rr & NRFX_RESET_REASON_OFF_MASK) {
        synoring_BootDiagnostics captured;
        power_diagnostics_boot_get(&captured);
        state.wake_reason = latched(&captured, TOUCH_PORT, TOUCH_PIN) ?
            synoring_WakeReason_WAKE_TOUCH : (latched(&captured, MOTION_PORT, MOTION_PIN) ?
            synoring_WakeReason_WAKE_MOTION : synoring_WakeReason_WAKE_UNKNOWN);
    } else state.wake_reason = rr ? synoring_WakeReason_WAKE_RESET : synoring_WakeReason_WAKE_POWER_ON;
}
void power_activity(void) { atomic_set(&activity_seconds, k_uptime_get() / 1000); }
bool power_suspending(void) { return suspending; }
void power_fill(synoring_PowerState *out) { *out = state; }
void power_init(void)
{
    // A completed SHIP removes the rail; the next charger insertion is the
    // only supported wake path on this PCB (there is no exposed /MR pin).
    if (state.wake_reason == synoring_WakeReason_WAKE_POWER_ON &&
        state.has_last_off && state.last_off_reason == synoring_PowerAction_POWER_SHIP &&
        pmic_vin_present()) state.wake_reason = synoring_WakeReason_WAKE_CHARGER;
    power_activity(); initialized = true;
}

int power_set_policy(const synoring_SetPowerPolicy *next)
{
    if (next->idle_timeout_s > 604800 || (!next->wake_on_touch && !next->wake_on_motion)) return -EINVAL;
    // VDD/UVLO monitoring is advisory only on this board. Keep this policy
    // reserved until a reliable battery measurement can justify auto-standby.
    int rc = settings_save_one("ring/power/policy", next, sizeof(*next));
    if (!rc) { policy = *next; power_activity(); }
    return rc;
}
int power_prepare(synoring_PowerAction next)
{
    if ((unsigned)next > synoring_PowerAction_POWER_REBOOT_HARD) return -EINVAL;
    power_diagnostics_action(next, synoring_PowerActionOutcome_POWER_ACTION_OUTCOME_REQUESTED, 0);
    int rc = 0;
    if (next == synoring_PowerAction_POWER_SHIP && !pmic_vin_present()) rc = -ENOTSUP;
    if (next == synoring_PowerAction_POWER_REBOOT_HARD && !pmic_available()) rc = -ENOTSUP;
    if (next == synoring_PowerAction_POWER_STANDBY &&
        (!policy.wake_on_touch && !policy.wake_on_motion)) rc = -EINVAL;
    if (!rc && !atomic_cas(&pending, 0, 1)) rc = -EBUSY;
    if (rc) {
        power_diagnostics_action(next, synoring_PowerActionOutcome_POWER_ACTION_OUTCOME_FAILED, rc);
        return rc;
    }
    action = next;
    return 0;
}

static void execute(struct k_work *work)
{
    ARG_UNUSED(work);
    power_diagnostics_quiesce(true);
    power_diagnostics_action(action, synoring_PowerActionOutcome_POWER_ACTION_OUTCOME_REQUESTED, 0);
    int rc = 0;
    if (action == synoring_PowerAction_POWER_STANDBY) {
        suspending = true;
        rc = stream_start(false);
        if (rc) goto failed;
        k_mutex_lock(&stream_lock, K_FOREVER);
        rc = imu_wake_on_motion(policy.wake_on_motion);
        if (rc) printk("[power] standby: IMU wake setup failed %d\n", rc);
        if (!rc) {
            rc = touch_low_power(policy.wake_on_touch);
            if (rc) printk("[power] standby: touch low-power setup failed %d\n", rc);
        }
        k_mutex_unlock(&stream_lock);
        if (rc) goto failed;
        // Active touch/motion during entry cancels sleep; never sleep with
        // an already asserted SENSE source and enter a reset loop.
        if ((policy.wake_on_touch && !nrf_gpio_pin_read(TOUCH_ABS)) ||
            (policy.wake_on_motion && nrf_gpio_pin_read(MOTION_ABS))) {
            power_diagnostics_action(action, synoring_PowerActionOutcome_POWER_ACTION_OUTCOME_CANCELLED, 0);
            power_diagnostics_quiesce(false);
            power_activity(); suspending = false; atomic_clear(&pending); return;
        }
    }
    /* Preserve the legacy key/format, but don't write a last-off intent before
     * standby preparation has passed. Diagnostic actions never force a write. */
    rc = settings_save_one("ring/power/last", &action, sizeof(action));
    if (rc) goto failed;
    state.last_off_reason = action; state.has_last_off = true;
    if (action == synoring_PowerAction_POWER_SHIP) {
        rc = pmic_enter_ship(); /* Successful command handoff, not physical off. */
    } else if (action == synoring_PowerAction_POWER_REBOOT_HARD) {
        rc = pmic_hw_reset();
    } else if (action == synoring_PowerAction_POWER_REBOOT_SOFT) {
        sys_reboot(SYS_REBOOT_COLD);
        rc = -EIO; /* Unexpected return is not completed. */
    } else {
        rc = bt_disable();
        if (rc) goto failed;
        nrf_gpio_cfg_sense_input(TOUCH_ABS, NRF_GPIO_PIN_PULLUP,
            policy.wake_on_touch ? NRF_GPIO_PIN_SENSE_LOW : NRF_GPIO_PIN_NOSENSE);
        nrf_gpio_cfg_sense_input(MOTION_ABS, NRF_GPIO_PIN_NOPULL,
            policy.wake_on_motion ? NRF_GPIO_PIN_SENSE_HIGH : NRF_GPIO_PIN_NOSENSE);
        /* Last PMIC action: no I2C reaches it after this. The rail stays up;
         * pmic_init() releases /LP again on the wake-up reset. Boards without
         * the pin simply stay in Active Battery mode. */
        (void)pmic_low_power(true);
        sys_poweroff();
        rc = -EIO; /* Nonreturning handoff remains REQUESTED in RAM. */
    }
    if (rc) goto failed;
    power_diagnostics_action(action, synoring_PowerActionOutcome_POWER_ACTION_OUTCOME_COMPLETED, 0);
    atomic_clear(&pending);
    return;
failed:
    power_diagnostics_action(action, synoring_PowerActionOutcome_POWER_ACTION_OUTCOME_FAILED, rc);
    power_diagnostics_quiesce(false);
    suspending = false;
    atomic_clear(&pending);
}
K_WORK_DELAYABLE_DEFINE(power_work, execute);
void power_execute_later(void) { k_work_reschedule(&power_work, K_MSEC(200)); }
void power_tick(void)
{
    if (!initialized || suspending) return;
    if (ble_connected()) { power_activity(); return; }
    if (imu_motion_pending()) power_activity();
    if (policy.idle_timeout_s && !atomic_get(&pending) &&
        (uint32_t)(k_uptime_get() / 1000 - atomic_get(&activity_seconds)) >= policy.idle_timeout_s) {
        if (!power_prepare(synoring_PowerAction_POWER_STANDBY)) power_execute_later();
    }
}
