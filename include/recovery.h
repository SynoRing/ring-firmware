#ifndef SYNORING_RECOVERY_H_
#define SYNORING_RECOVERY_H_
/*
 * Automatic reset when start-up fails, so that a transient fault (a marginal
 * supply contact, a crystal that did not start) does not leave the ring dead
 * until it is power-cycled.
 *
 * One retained byte, POWER.GPREGRET2, carries the record across the reset. It
 * survives a soft reset and reads 0 after power-on, so the counts below mean
 * "in a row since power-on or since the last healthy boot".
 */
#include <stdbool.h>
#include <stdint.h>

enum recovery_cause {
	RECOVERY_NONE = 0,
	RECOVERY_PMIC_INIT,	/* pmic_init() failed */
	RECOVERY_BLE_INIT,	/* ble_service_init() failed */
	RECOVERY_RADIO_ASSERT,	/* MPSL or SoftDevice Controller assert */
};

/* An init failure resets this many times in a row. After that the boot carries
 * on without the failed part, as it always did, so that a permanent fault does
 * not become an endless reset loop in which BLE (the OTA channel) never comes
 * up. A radio-stack assert has nothing to carry on with and always resets. */
#define RECOVERY_INIT_RETRIES		3
#define RECOVERY_ASSERT_COUNT_MAX	15
/* A complete boot that is still up after this long counts as healthy. */
#define RECOVERY_SETTLE_MS		10000

struct recovery_record {
	enum recovery_cause cause;	/* why the previous boot reset itself */
	uint8_t init_resets;		/* 0..RECOVERY_INIT_RETRIES */
	uint8_t assert_resets;		/* saturates at RECOVERY_ASSERT_COUNT_MAX */
};

/* Retained-byte layout and retry budget: pure, see tests/host/test_recovery.py. */
struct recovery_record recovery_decode(uint8_t reg);
uint8_t recovery_encode(const struct recovery_record *record);
/* Count one more reset for `cause`. False when its retries are used up. */
bool recovery_note(struct recovery_record *record, enum recovery_cause cause);

/* Print what the previous boot recorded and consume its cause. Call first. */
void recovery_boot(void);
/* The record as it was when this boot started. */
void recovery_boot_get(struct recovery_record *out);
/* Record `cause` and reset. Returns only when the retries are used up. */
void recovery_reset(enum recovery_cause cause);
/* The boot is complete and has stayed up: count from zero again. */
void recovery_healthy(void);

#endif /* SYNORING_RECOVERY_H_ */
