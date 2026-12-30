#include "recovery.h"

/* Retained byte: bits 7:6 cause, 5:4 init-failure resets, 3:0 radio-assert resets. */
_Static_assert(RECOVERY_RADIO_ASSERT <= 3, "cause is a 2-bit field");
_Static_assert(RECOVERY_INIT_RETRIES <= 3, "init-failure count is a 2-bit field");
_Static_assert(RECOVERY_ASSERT_COUNT_MAX <= 15, "radio-assert count is a 4-bit field");

struct recovery_record recovery_decode(uint8_t reg)
{
	struct recovery_record record = {
		.cause = (enum recovery_cause)(reg >> 6),
		.init_resets = (reg >> 4) & 0x3,
		.assert_resets = reg & 0xF,
	};
	return record;
}

uint8_t recovery_encode(const struct recovery_record *record)
{
	return (uint8_t)((((unsigned)record->cause & 0x3) << 6) |
			 ((record->init_resets & 0x3) << 4) | (record->assert_resets & 0xF));
}

bool recovery_note(struct recovery_record *record, enum recovery_cause cause)
{
	if (cause == RECOVERY_RADIO_ASSERT) {
		if (record->assert_resets < RECOVERY_ASSERT_COUNT_MAX) {
			record->assert_resets++;
		}
	} else if (cause == RECOVERY_PMIC_INIT || cause == RECOVERY_BLE_INIT) {
		if (record->init_resets >= RECOVERY_INIT_RETRIES) {
			return false;
		}
		record->init_resets++;
	} else {
		return false;
	}
	record->cause = cause;
	return true;
}
