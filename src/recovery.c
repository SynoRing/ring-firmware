#include "recovery.h"
#include <zephyr/kernel.h>
#include <zephyr/sys/printk.h>
#include <zephyr/sys/reboot.h>
#include <hal/nrf_power.h>
#include <mpsl/mpsl_assert.h>
#include <string.h>

/* GPREGRET2. GPREGRET is left alone: bootloaders use it for their own flags. */
#define RETAINED	1

static struct recovery_record at_boot;

static struct recovery_record load(void)
{
	return recovery_decode((uint8_t)nrf_power_gpregret_get(NRF_POWER, RETAINED));
}

static void store(const struct recovery_record *record)
{
	nrf_power_gpregret_set(NRF_POWER, RETAINED, recovery_encode(record));
}

static const char *text(enum recovery_cause cause)
{
	switch (cause) {
	case RECOVERY_PMIC_INIT:	return "PMIC init failed";
	case RECOVERY_BLE_INIT:		return "BLE init failed";
	case RECOVERY_RADIO_ASSERT:	return "radio stack assert";
	default:			return "none";
	}
}

void recovery_boot(void)
{
	at_boot = load();
	if (at_boot.cause != RECOVERY_NONE) {
		printk("[recovery] previous boot reset itself: %s "
		       "(init-failure resets %u/%u, radio-assert resets %u, in a row)\n",
		       text(at_boot.cause), at_boot.init_resets, RECOVERY_INIT_RETRIES,
		       at_boot.assert_resets);
	}
	/* The cause is reported once, so a later reset from elsewhere (debugger,
	 * host command) is not mistaken for a recovery. The counts stay. */
	struct recovery_record keep = at_boot;
	keep.cause = RECOVERY_NONE;
	store(&keep);
}

void recovery_boot_get(struct recovery_record *out)
{
	*out = at_boot;
}

void recovery_reset(enum recovery_cause cause)
{
	struct recovery_record record = load();

	if (!recovery_note(&record, cause)) {
		printk("[recovery] %s: %u resets in a row did not help, carrying on\n",
		       text(cause), RECOVERY_INIT_RETRIES);
		return;
	}
	store(&record);
	printk("[recovery] %s: resetting\n", text(cause));
	/* The RTT buffer does not survive the reset; give a polling reader time
	 * to take the lines above. */
	k_busy_wait(100 * USEC_PER_MSEC);
	sys_reboot(SYS_REBOOT_COLD);
}

void recovery_healthy(void)
{
	struct recovery_record none = {0};

	store(&none);
}

/* Application sinks for CONFIG_MPSL_ASSERT_HANDLER and
 * CONFIG_BT_CTLR_ASSERT_HANDLER. The library defaults print the same line and
 * then k_oops(), which halts for good under CONFIG_RESET_ON_FATAL_ERROR=n. */
static void radio_assert(const char *who, const char *file, uint32_t line)
{
	char id[11] = {0};

	strncpy(id, file, sizeof(id) - 1);
	printk("%s ASSERT: %s, %u\n", who, id, (unsigned)line);
	recovery_reset(RECOVERY_RADIO_ASSERT);
	k_oops();	/* not reached: a radio assert always resets */
}

void mpsl_assert_handle(char *file, uint32_t line)
{
	radio_assert("MPSL", file, line);
}

void bt_ctlr_assert_handle(char *file, uint32_t line);
void bt_ctlr_assert_handle(char *file, uint32_t line)
{
	radio_assert("SoftDevice Controller", file, line);
}
