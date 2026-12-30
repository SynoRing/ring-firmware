"""Run production touch settings / initialization / apply code against fake settings storage and I2C."""
import os
import subprocess
import tempfile
from pathlib import Path

import pytest

from test_touch_save import find_cc


REPO = Path(__file__).resolve().parents[2]
PREFIX = r'''
#include "touch_tracker.h"
#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>
#include <errno.h>
#include <assert.h>
typedef intptr_t ssize_t;
typedef ssize_t (*settings_read_cb)(void *, void *, size_t);
#define ARG_UNUSED(x) (void)(x)
#define printk(...) ((void)0)
#define TOUCH_SETTINGS_KEY "ring/touch/config_v1"
#define K_FOREVER 0
#define MBR3_ADDR 0x37
#define REG_CONFIG_CRC 0x7e
#define REG_FAMILY_ID 0x8f
#define REG_DEVICE_ID 0x90
static struct touch_config applied_config = TOUCH_CONFIG_DEFAULT;
static struct touch_tracker tracker;
static bool config_known, debug_pending;
static int config_lock, touch_io_lock, device_id;
static const void *i2c_dev;
typedef int k_spinlock_key_t;
static int k_spin_lock(void *p) { return 0; }
static void k_spin_unlock(void *p, int k) {}
static void k_mutex_lock(void *p, int k) {}
static void k_mutex_unlock(void *p) {}
static void k_msleep(int ms) {}
static uint16_t chip_crc;
static int writes, provisions, save_error, provision_error, load_error, read_error;
static unsigned char saved[64];
static size_t saved_len;
static bool has_saved;
static uint16_t le16(const uint8_t *p) { return p[0] | (p[1] << 8); }
static int device_is_ready(const void *p) { return 1; }
static int resets, reset_error;
static int mbr3_reset(void) { resets++; return reset_error; }
#define MBR3_RETRY(call) (call)
#define BIT(n) (1U << (n))
static int rd16(uint8_t reg, uint16_t *v) { *v = chip_crc; return 0; }
static int i2c_reg_read_byte(const void *p, int a, int r, uint8_t *v) { *v = 1; return 0; }
static int settings_subsys_init(void) { return 0; }
static ssize_t read_saved(void *arg, void *data, size_t len) {
    if (read_error) return read_error;
    memcpy(data, saved, len); return len;
}
static int settings_load_subtree_direct(const char *key,
    int (*cb)(const char *, size_t, settings_read_cb, void *, void *), void *p) {
    assert(!strcmp(key, TOUCH_SETTINGS_KEY));
    if (load_error) return load_error;
    return has_saved ? cb(NULL, saved_len, read_saved, NULL, p) : 0;
}
static int settings_save_one(const char *key, const void *data, size_t len) {
    assert(!strcmp(key, TOUCH_SETTINGS_KEY)); assert(len == 23);
    if (save_error) return save_error;
    if (has_saved && saved_len == len && !memcmp(saved, data, len)) return 0;
    memcpy(saved, data, len); saved_len = len; has_saved = true; writes++; return 0;
}
'''
PROVISION = r'''
static int provision(void) {
    provisions++;
    if (provision_error) return provision_error;
    chip_crc = le16(&mbr3_config[126]); return 0;
}
'''
SUFFIX = r'''
static void expect(struct touch_config expected) {
    struct touch_config actual;
    assert(touch_get_config(&actual));
    assert(actual.enter_threshold == expected.enter_threshold);
    assert(actual.hold_threshold == expected.hold_threshold);
    assert(actual.noise_floor == expected.noise_floor);
    assert(actual.release_ms == expected.release_ms);
    assert(actual.sensitivity == expected.sensitivity);
    assert(!memcmp(actual.electrode_offset, expected.electrode_offset, sizeof(actual.electrode_offset)));
    assert(!memcmp(actual.electrode_gain, expected.electrode_gain, sizeof(actual.electrode_gain)));
}
static uint16_t crc_for(struct touch_config c) { return configure_sensitivity(&c); }
static uint16_t crc_uniform(unsigned s) {
    struct touch_config c = TOUCH_CONFIG_UNIFORM(180, 140, 50, 40, s);
    return crc_for(c);
}
int main(void) {
    struct touch_config defaults = TOUCH_CONFIG_DEFAULT;
    struct touch_config custom = TOUCH_CONFIG_UNIFORM(65, 61, 50, 40, 0);
    assert(defaults.enter_threshold == 180 && defaults.hold_threshold == 140);
    assert(defaults.noise_floor == 50 && defaults.release_ms == 40);
    assert(defaults.sensitivity == 1);
    /* Check the literal BEFORE init regenerates it and could hide a stale CRC. */
    uint8_t embedded[128];
    memcpy(embedded, mbr3_config, sizeof(embedded));
    uint16_t default_crc = configure_sensitivity(&defaults);
    fprintf(stderr, "default sensitivity bytes=%02X/%02X CRC=%04X\n",
            mbr3_config[8], mbr3_config[9], default_crc);
    assert(mbr3_config[8] == 0x45 && mbr3_config[9] == 0x15);
    assert(!memcmp(embedded, mbr3_config, sizeof(embedded)));
    assert(touch_init() == 0); expect(defaults);
    assert(chip_crc == default_crc);
    assert(writes == 0);
    /* A saved record from the old sensitivity-3 default must win unchanged. */
    const uint8_t legacy[] = {180, 140, 50, 40, 3};
    memcpy(saved, legacy, sizeof(legacy)); saved_len = 5; has_saved = true;
    struct touch_config old_defaults = TOUCH_CONFIG_UNIFORM(180, 140, 50, 40, 3);
    assert(touch_init() == 0); expect(old_defaults);
    assert(chip_crc == crc_uniform(3));
    assert(writes == 0 && !memcmp(saved, legacy, sizeof(legacy)));
    assert(touch_set_config(&custom) == 0); expect(custom);
    assert(writes == 1); int count = provisions;
    assert(touch_set_config(&custom) == 0);
    assert(writes == 1 && provisions == count);
    assert(touch_init() == 0); expect(custom); /* MCU reset, chip remains powered */
    assert(provisions == count && writes == 1);
    chip_crc = 0; /* chip config absent/mismatched on next boot */
    assert(touch_init() == 0); expect(custom);
    assert(provisions == count + 1 && chip_crc == crc_uniform(0));
    struct touch_config software = TOUCH_CONFIG_UNIFORM(100, 70, 20, 65, 0);
    save_error = -ENOSPC;
    assert(touch_set_config(&software) == -ENOSPC); expect(custom);
    assert(touch_set_config(&defaults) == -ENOSPC); expect(custom);
    assert(chip_crc == crc_uniform(0)); /* gain rolled back */
    const uint8_t custom_saved[] = {65, 61, 50, 40, 0, 0, 0, 0, 0, 0, 0,
        100, 0, 100, 0, 100, 0, 100, 0, 100, 0, 100, 0};
    assert(saved_len == sizeof(custom_saved));
    assert(writes == 1 && !memcmp(saved, custom_saved, sizeof(custom_saved)));
    save_error = 0;
    assert(touch_init() == 0); expect(custom);
    provision_error = -EIO;
    assert(touch_set_config(&defaults) == -EIO);
    assert(!config_known && writes == 1); /* failed rollback is surfaced */
    provision_error = 0;
    assert(touch_init() == 0); expect(custom);
    struct touch_config invalid = TOUCH_CONFIG_UNIFORM(256, 61, 50, 40, 0);
    assert(touch_set_config(&invalid) == -ERANGE); expect(custom);
    assert(touch_set_config(&software) == 0);
    assert(touch_init() == 0); expect(software);
    assert(touch_set_config(&defaults) == 0);
    assert(touch_init() == 0); expect(defaults); /* reset defaults also persists */
    /* Per-electrode tuning. Software gains alone: saved, no chip write. */
    struct touch_config tuned = defaults;
    tuned.electrode_gain[0] = 222; tuned.electrode_gain[5] = 25; tuned.electrode_gain[2] = 400;
    count = provisions; int stored = writes;
    assert(touch_set_config(&tuned) == 0); expect(tuned);
    assert(provisions == count && writes == stored + 1);
    assert(saved_len == 23 && saved[11] == 222 && saved[12] == 0 &&
           saved[15] == 0x90 && saved[16] == 1 && saved[21] == 25);
    /* Chip offsets: electrodes are [CS1,CS6,CS5,CS4,CS0,CS3], two bits each,
     * CS0..3 in byte 8 and CS4..7 in byte 9. Base 1: CS1 -> 0, CS3 -> 3, CS5 -> 2. */
    tuned.electrode_offset[0] = -1; tuned.electrode_offset[5] = 2; tuned.electrode_offset[2] = 1;
    assert(touch_set_config(&tuned) == 0); expect(tuned);
    assert(provisions == count + 1 && writes == stored + 2);
    assert(mbr3_config[8] == 0xC1 && mbr3_config[9] == 0x19);
    assert(chip_crc == le16(&mbr3_config[126]) && chip_crc != default_crc);
    assert(saved[5] == 0xFF && saved[7] == 1 && saved[10] == 2);
    /* Same effective chip levels written another way: base 0, offsets +1. */
    struct touch_config shifted = tuned;
    shifted.sensitivity = 0;
    for (int i = 0; i < 6; i++) shifted.electrode_offset[i] = tuned.electrode_offset[i] + 1;
    assert(touch_config_valid(&shifted));
    assert(touch_set_config(&shifted) == 0); expect(shifted);
    assert(provisions == count + 1); /* chip untouched */
    assert(touch_set_config(&tuned) == 0);
    assert(touch_init() == 0); expect(tuned); /* reboot restores both lists */
    assert(provisions == count + 1);
    chip_crc = 0; /* chip lost its configuration: rebuilt from the saved lists */
    assert(touch_init() == 0); expect(tuned);
    assert(mbr3_config[8] == 0xC1 && mbr3_config[9] == 0x19 && provisions == count + 2);
    struct touch_config beyond = tuned;
    beyond.sensitivity = 2; /* 2 + 2 leaves the chip's 0..3 range */
    assert(touch_set_config(&beyond) == -ERANGE); expect(tuned);
    save_error = -ENOSPC; /* a failed save puts the old chip levels back */
    assert(touch_set_config(&defaults) == -ENOSPC); expect(tuned);
    assert(mbr3_config[8] == 0xC1 && mbr3_config[9] == 0x19 && chip_crc == le16(&mbr3_config[126]));
    save_error = 0;
    assert(touch_set_config(&defaults) == 0);
    assert(touch_init() == 0); expect(defaults);
    assert(chip_crc == default_crc);
    saved_len = 4;
    assert(touch_init() == 0); expect(defaults);
    saved_len = 22;
    assert(touch_init() == 0); expect(defaults);
    saved_len = 23; saved[11] = 24; /* gain below the allowed range */
    assert(touch_init() == 0); expect(defaults);
    saved_len = 5; saved[0] = 0;
    assert(touch_init() == 0); expect(defaults);
    saved_len = 5; saved[0] = 180; /* a record without the per-electrode part is accepted */
    assert(touch_init() == 0); expect(defaults);
    /* Recalibration: one chip reset, no provisioning, no NVS write, settings kept. */
    count = provisions; int saves = writes, before = resets;
    assert(touch_recalibrate() == 0); expect(defaults);
    assert(resets == before + 1 && provisions == count && writes == saves);
    reset_error = -EIO; /* chip did not answer after the reset */
    assert(touch_recalibrate() == -EIO && !config_known);
    assert(touch_recalibrate() == -EIO && resets == before + 2); /* unknown chip: not reset again */
    reset_error = 0;
    assert(touch_init() == 0); expect(defaults);
    chip_crc ^= 1; /* chip came back with another configuration */
    assert(touch_recalibrate() == -EIO && !config_known);
    assert(touch_init() == 0); expect(defaults);
    read_error = -EIO;
    assert(touch_init() == -EIO && !config_known);
    read_error = 0; load_error = -EIO;
    assert(touch_init() == -EIO && !config_known);
    puts("PASS: reboot, chip reconciliation, durable defaults, corruption, write/read errors, rollback");
    return 0;
}
'''


def test_touch_persistence_and_rollback():
    cc = find_cc()
    if cc is None:
        pytest.skip("No host C compiler")
    source = (REPO / "src/touch.c").read_text(encoding="utf-8")
    config = source[source.index("static uint8_t mbr3_config[128]"):
                    source.index("/* The MBR3 sleeps between scans")]
    body = source[source.index("/* Explicit byte encoding"):
                  source.index("/* Debug helper (not called")]
    with tempfile.TemporaryDirectory(prefix="touch-persist-") as tmp:
        path = Path(tmp) / "test.c"
        binary = Path(tmp) / ("test.exe" if os.name == "nt" else "test")
        path.write_text(PREFIX + config + PROVISION + body + SUFFIX, encoding="utf-8")
        subprocess.run([cc, "-std=c11", "-I", str(REPO / "include"), str(path),
                        str(REPO / "src/touch_tracker.c"), "-o", str(binary)], check=True)
        result = subprocess.run([str(binary)], capture_output=True, text=True)
        assert result.returncode == 0, result.stdout + result.stderr
