#include "power_fake.h"
#include "power_diagnostics.h"
#include "pmic.h"
#include <string.h>
#include <stdio.h>
#include <limits.h>

/* Production owner and PMIC adapters, only Zephyr/hardware dependencies faked. */
#include "../../src/power_diagnostics.c"
#include "../../src/pmic.c"

struct device fake_device;
struct fake_power_regs fake_power;
struct fake_gpio_regs fake_p0, fake_p1;
static uint8_t regs[256], saved[POWER_DIAG_RECORD_SIZE];
static unsigned reads[256], writes[256], save_calls;
static uint16_t fail_mask;
static int readback_fail = -1, readback_corrupt = -1;
static uint8_t post_verify_flag;
static bool ready = true;
static int save_error;
static uint64_t now, identity = 42;
uint64_t devclock_us(void) { return now; }
uint64_t devclock_boot_id(void) { return identity; }
bool device_is_ready(const struct device *d) { (void)d; return ready; }
int printk(const char *fmt, ...) { (void)fmt; return 0; }
int i2c_reg_read_byte(const struct device *d, unsigned address, uint8_t reg, uint8_t *value)
{
    (void)d; assert(address == 0x6b);
    assert(pmic_io_lock.depth == 1 && diag_cache_lock.depth == 0);
    ++reads[reg]; now += 10;
    *value = regs[reg];
    if (writes[reg] && reg == readback_fail) return -EIO;
    if (writes[reg] && reg == readback_corrupt) *value ^= 2;
    if (reg == 0x15 && writes[reg]) {
        regs[6] |= post_verify_flag; /* Event first observed by the post-init poll. */
        post_verify_flag = 0;
    }
    /* Real RC consumption occurs even on an uncertain failed transfer. */
    if (reg >= 3 && reg <= 6) regs[reg] = 0;
    for (unsigned i = 0; i < POWER_DIAG_REG_COUNT; ++i)
        if (power_diag_registers[i] == reg && (fail_mask & (1U << i))) return -EIO;
    return 0;
}
int i2c_reg_write_byte(const struct device *d, unsigned address, uint8_t reg, uint8_t value)
{
    (void)d; assert(address == 0x6b && pmic_io_lock.depth == 1 && !diag_cache_lock.depth);
    assert(reg < 3 || reg > 6); /* No W1C writes to PMIC RC registers. */
    ++writes[reg]; regs[reg] = value; return 0;
}
int settings_save_one(const char *key, const void *record, size_t size)
{
    assert(!strcmp(key, "diag/v1") && size == sizeof(saved));
    assert(pmic_io_lock.depth == 1 && !diag_cache_lock.depth);
    ++save_calls;
    if (!save_error) memcpy(saved, record, size);
    return save_error;
}
static int read_saved(void *arg, void *out, size_t size)
{ (void)arg; memcpy(out, saved, size); return (int)size; }
static int read_short(void *arg, void *out, size_t size)
{ (void)arg; (void)out; return (int)size - 1; }
static void reset(void)
{
    memset(&latest, 0, sizeof(latest)); memset(history, 0, sizeof(history));
    memset(&boot, 0, sizeof(boot)); memset(&checkpoint, 0, sizeof(checkpoint));
    memset(&write_gate, 0, sizeof(write_gate)); history_count = history_head = 0;
    memset(&faults, 0, sizeof(faults));
    power_transition = false;
    memset(regs, 0, sizeof(regs)); memset(reads, 0, sizeof(reads)); memset(writes, 0, sizeof(writes));
    fail_mask = 0; now = 100; identity = 42; ready = true; save_error = 0; save_calls = 0;
    readback_fail = readback_corrupt = -1; post_verify_flag = 0;
    regs[0] = 1; regs[0x17] = 0x80; regs[0x37] = 0x40;
}
static void poll(void) { now += 1000000; pmic_diagnostics_poll(); }
static void test_rc_and_cache(void)
{
    reset(); regs[3] = 0x20; regs[4] = 0x10; regs[6] = 0x20;
    assert(pmic_init() == 0);
    assert(latest.flags == 0x20001020 && latest.history_complete);
    assert(history[0].raw[6] == 0x20 && history[1].raw[6] == 0);
    assert(history[0].charge == synoring_PowerChargeState_POWER_CHARGE_FAULT_UNRESOLVED);
    assert(latest.charge == synoring_PowerChargeState_POWER_CHARGE_FAULT_UNRESOLVED);
    for (unsigned i = 0; i < 7; ++i) assert(reads[i] == 2);
    unsigned before[256]; memcpy(before, reads, sizeof(reads));
    power_diagnostics_dump("test");
    assert(pmic_available() && pmic_vin_present() && pmic_is_charging() && !pmic_charge_done());
    bool vin, uvlo; assert(!pmic_read_supply_state(&vin, &uvlo) && vin && !uvlo);
    synoring_PowerDiagnostics d; power_diagnostics_get(&d);
    assert(d.sample_seq == 2 && d.raw_registers.size == 11 && d.has_boot);
    assert(!memcmp(before, reads, sizeof(reads)));
    poll(); assert(latest.flags == 0x20001020); /* history survives destructive reads */
    assert(!(latest.reasons & synoring_PowerReason_POWER_REASON_BAT_UVLO)); /* FLAG1 ambiguity */
    fail_mask = BIT(0) | BIT(4); regs[0] = 0xff; regs[4] = 0xff; poll();
    assert(latest.valid_mask == 0x7ee && latest.error == -EIO && latest.error_count == 2);
    assert(!latest.history_complete && latest.raw[0] == 0 && latest.raw[4] == 0);
    assert(latest.input == synoring_PowerInputState_POWER_INPUT_UNKNOWN && latest.charge == 6);
    assert(latest.flags == 0x20001020 && !pmic_available());
    fail_mask = 0; regs[0] = 1; poll();
    assert(!latest.history_complete && !latest.error && latest.error_count == 2);
    uint32_t seq = latest.seq;
    now += POWER_DIAG_FRESH_US + 1;
    assert(!pmic_available() && pmic_read_supply_state(&vin, &uvlo));
    power_diagnostics_get(&d); assert(d.sample_seq == seq); /* no invented fresh data */
    for (unsigned i = 0; i < 25; ++i) poll();
    struct power_diag_sample samples[16];
    assert(power_diagnostics_history(samples, 16) == 16);
    assert(samples[15].seq == latest.seq && samples[0].seq == latest.seq - 15);
    latest.error_count = UINT32_MAX; latest.seq = UINT32_MAX; latest.transition_seq = UINT32_MAX;
    fail_mask = 0x7ff; poll();
    assert(latest.error_count == UINT32_MAX && latest.seq == 1 && latest.transition_seq == 1);
    assert(!latest.valid_mask && !latest.history_complete);
    reset(); ready = false; assert(pmic_init() == -ENODEV && !latest.history_complete);
}
static void test_states(void)
{
    reset(); poll(); assert(latest.charge == 5 && (latest.reasons & 4));
    regs[1] = 1; poll(); assert(latest.charge == 2); /* hot with TS enabled */
    regs[0x17] = 0; poll(); assert(latest.charge == 5); /* hot, TS disabled */
    regs[2] = 1; poll(); assert(latest.charge == 2); /* TS_OPEN still disables */
    regs[2] = 0; regs[1] = 6; regs[0x17] = 0x80; poll(); assert(latest.charge == 5);
    regs[0x17] = 0xc0; poll(); assert(latest.charge == 5); /* warm/cool aren't stop */
    regs[1] = 0x10; regs[0] = 0x1f; poll(); assert(latest.charge == 5); /* UVLO/limits */
    regs[0] = 0x21; poll(); assert(latest.charge == 3);
    regs[0] = 0x41; poll(); assert(latest.charge == 4);
    regs[0x37] |= 1; poll(); assert(latest.charge == 2);
    regs[0] = 0; poll(); assert(latest.charge == 1);
    regs[0] = 1; regs[0x37] &= ~1; regs[1] = 0x20; poll(); assert(latest.charge == 6);
    regs[1] = 0; fail_mask = BIT(7); poll(); assert(latest.charge == 0);
    assert(latest.reasons & synoring_PowerReason_POWER_REASON_TS_CONFIG_UNKNOWN);
    fail_mask = BIT(3); poll(); assert(latest.charge == 5 && !latest.history_complete);
    fail_mask = 0;
    for (unsigned bit = 4; bit <= 6; ++bit) {
        reset();
        regs[6] = BIT(bit); poll(); assert(latest.charge == 6);
        uint32_t flags = latest.flags, transition = latest.transition_seq;
        poll(); assert(latest.charge == (bit == 4 ? 5 : 6) && latest.flags == flags && latest.transition_seq != transition);
    }
    uint32_t transition = latest.transition_seq; poll(); assert(latest.transition_seq == transition);
}
static void test_boot_and_record(void)
{
    reset(); fake_power.RESETREAS = 0x80000001; fake_p0.LATCH = 0x20; fake_p1.LATCH = 8;
    capture_boot();
    assert(boot.resetreas_valid && boot.resetreas_raw == 0x80000001 && boot.gpio_latch_p0 == 0x20);
#ifdef TEST_NO_P1
    assert(boot.gpio_latch_valid_mask == 1 && boot.gpio_latch_p1 == 0);
#else
    assert(boot.gpio_latch_valid_mask == 3 && boot.gpio_latch_p1 == 8);
#endif
    assert(fake_power.RESETREAS == boot.resetreas_raw && fake_p0.LATCH == boot.gpio_latch_p0);
    /* Fake registers retain the written W1C mask. Simulate hardware clearing. */
    fake_power.RESETREAS = fake_p0.LATCH = fake_p1.LATCH = 0;
    synoring_BootDiagnostics copy; power_diagnostics_boot_get(&copy);
    assert(copy.resetreas_raw == 0x80000001);
    capture_boot(); assert(boot.resetreas_valid && !boot.resetreas_raw && boot.capture_stage == 1);
    poll();
    for (unsigned outcome = 1; outcome <= 4; ++outcome) {
        power_diagnostics_action(synoring_PowerAction_POWER_STANDBY, (synoring_PowerActionOutcome)outcome, -EIO);
        assert(checkpoint.action_outcome == outcome && checkpoint.power_action == 1);
        power_diag_record_encode(saved, &checkpoint, &latest);
        synoring_PowerCheckpoint decoded;
        assert(power_diag_record_decode(saved, sizeof(saved), &decoded));
        assert(decoded.action_outcome == outcome && decoded.action_error == (outcome == 3 ? -EIO : 0));
    }
    assert(!power_diag_record_decode(saved, sizeof(saved) - 1, &checkpoint));
    uint8_t bad[80]; memcpy(bad, saved, 80); bad[56] ^= 1;
    assert(!power_diag_record_decode(bad, sizeof(bad), &checkpoint));
    assert(load_diag("v1", sizeof(saved) - 1, read_saved, NULL) == -EINVAL);
    assert(load_diag("v1", sizeof(saved), read_short, NULL) == -EIO);
    assert(load_diag("v1", sizeof(saved), read_saved, NULL) == 0 && !boot.has_previous_checkpoint);
    identity = 43;
    assert(load_diag("v1", sizeof(saved), read_saved, NULL) == 0 && boot.has_previous_checkpoint);
    assert(boot.previous_checkpoint.boot_id == 42 && boot.previous_checkpoint.source == 2);
    saved[76] ^= 1;
    assert(load_diag("v1", sizeof(saved), read_saved, NULL) == -EINVAL);
    assert(boot.previous_checkpoint.boot_id == 42); /* invalid load never replaces good evidence */
}
static synoring_SupplyMonitor supply = {.supply_mv = 3000, .supply_valid = true, .pmic_valid = true};
static void tick(void) { poll(); power_diagnostics_checkpoint_tick(&supply); }
static void test_nvs_gate(void)
{
    for (unsigned boot_loop = 0; boot_loop < 10; ++boot_loop) {
        reset(); for (unsigned i = 0; i < 120; ++i) tick(); assert(!save_calls);
    }
    reset(); now = POWER_DIAG_MIN_BOOT_US;
    power_diagnostics_quiesce(true);
    for (unsigned i = 0; i < 120; ++i) tick(); assert(!save_calls);
    power_diagnostics_quiesce(false); tick(); assert(save_calls == 1);
    reset(); now = POWER_DIAG_MIN_BOOT_US;
    for (unsigned i = 0; i < 60; ++i) tick(); assert(!save_calls);
    tick(); assert(save_calls == 1 && write_gate.attempted);
    uint8_t committed[80]; memcpy(committed, saved, sizeof(saved));
    for (unsigned i = 0; i < 3600; ++i) tick(); assert(save_calls == 1);
    for (unsigned mode = 0; mode < 6; ++mode) {
        reset(); now = POWER_DIAG_MIN_BOOT_US;
        if (mode == 0) regs[0] = 0;
        if (mode == 1) regs[1] = 0x10;
        if (mode == 2) fail_mask = 1;
        if (mode == 3) supply.low = true;
        if (mode == 4) supply.supply_valid = false;
        if (mode == 5) supply.supply_mv = 2800;
        for (unsigned i = 0; i < 65; ++i) tick(); assert(!save_calls);
        supply = (synoring_SupplyMonitor){.supply_mv=3000, .supply_valid=true, .pmic_valid=true};
    }
    reset(); now = POWER_DIAG_MIN_BOOT_US; tick();
    for (unsigned i = 0; i < 100; ++i) power_diagnostics_checkpoint_tick(&supply);
    assert(!save_calls); /* duplicate cache cannot advance safe window */
    now += 100000000; power_diagnostics_checkpoint_tick(&supply); assert(!write_gate.tracking);
    for (unsigned i = 0; i < 60; ++i) tick(); assert(!save_calls);
    tick(); assert(save_calls == 1);
    for (unsigned mode = 0; mode < 2; ++mode) {
        reset(); memcpy(saved, committed, 80); now = POWER_DIAG_MIN_BOOT_US;
        save_error = mode ? -EIO : -ENOSPC;
        for (unsigned i = 0; i < 120; ++i) tick();
        assert(save_calls == 1 && !memcmp(committed, saved, 80));
    }
}
static void assert_pending(uint32_t flags)
{
    assert(latest.charge == synoring_PowerChargeState_POWER_CHARGE_FAULT_UNRESOLVED);
    assert(latest.flags == flags);
    assert(!(latest.reasons & (synoring_PowerReason_POWER_REASON_SAFETY_TIMER_EVENT |
                              synoring_PowerReason_POWER_REASON_I2C_WATCHDOG_EVENT)));
    assert(latest.reasons & synoring_PowerReason_POWER_REASON_CE_UNKNOWN);
}
static void test_safety_persistence(void)
{
    reset(); regs[6] = 0x20; assert(pmic_init() == 0);
    assert_pending(0x20000000); /* Full configuration readback is not VIN or CE evidence. */
    unsigned before[256]; memcpy(before, writes, sizeof(before));
    for (unsigned i = 0; i < 6; ++i) {
        regs[0] = i % 3 == 0 ? 1 : i % 3 == 1 ? 0x21 : 0x41;
        poll(); assert_pending(0x20000000); /* RC zero cannot override pending with DONE/CV. */
    }
    fail_mask = BIT(0) | BIT(6); regs[0] = 0; poll();
    assert(latest.input == synoring_PowerInputState_POWER_INPUT_UNKNOWN);
    fail_mask = 0; regs[0] = 1; poll(); assert_pending(0x20000000);
    fail_mask = BIT(6); poll(); assert_pending(0x20000000);
    fail_mask = 0; poll(); assert_pending(0x20000000);
    assert(!latest.history_complete && !memcmp(before, writes, sizeof(before)));
    puts("PASS: safety preinit/postpoll and repeated FLAG3=0/DONE/CV remain unresolved; no writes");
}
static void test_safety_recovery(void)
{
    reset(); regs[6] = 0x20; poll();
    regs[0] = 0; fail_mask = BIT(0); poll(); /* Failed zero is not an observed exit. */
    fail_mask = 0; regs[0] = 1; poll(); assert_pending(0x20000000);
    regs[0] = 0; poll(); assert(latest.charge == 1);
    regs[0] = 1; fail_mask = BIT(6); poll(); assert_pending(0x20000000);
    fail_mask = 0; poll(); assert_pending(0x20000000); /* Lost RC evidence invalidates cycle. */
    regs[0] = 0; poll(); regs[0] = 1; regs[6] = 0x20; poll();
    assert(latest.charge == 6); /* Same-sample recurrence wins over recovery. */
    poll(); assert_pending(0x20000000);
    unsigned before[256]; memcpy(before, writes, sizeof(before));
    regs[0] = 0; poll(); assert(latest.charge == 1);
    regs[0] = 1; poll(); assert(latest.charge == 5 && latest.flags == 0x20000000);
    assert(!latest.history_complete && !memcmp(before, writes, sizeof(before)));
    regs[6] = 0x20; poll(); poll(); assert_pending(0x20000000);
    reset(); regs[0] = 0; regs[6] = 0x20; poll();
    regs[0] = 1; poll(); assert_pending(0x20000000); /* No observed starting valid VIN. */
    regs[0] = 0; poll(); regs[0] = 1; poll(); assert(latest.charge == 5);
    puts("PASS: safety needs observed valid/invalid/valid VIN; failed RC/STAT and recurrent event cannot recover; history retained");
}
static void test_watchdog_verification(void)
{
    reset(); regs[6] = 0x40; poll();
    for (unsigned i = 0; i < 4; ++i) { poll(); assert_pending(0x40000000); }
    regs[0] = 0; poll(); regs[0] = 1; poll(); assert_pending(0x40000000);
    const int verified[] = {0x1d, 0x12, 0x13, 0x17, 0x14, 0x15};
    for (unsigned i = 0; i < sizeof(verified) / sizeof(verified[0]); ++i) {
        for (unsigned corrupt = 0; corrupt < 2; ++corrupt) {
            reset(); regs[6] = 0x40;
            if (corrupt) readback_corrupt = verified[i]; else readback_fail = verified[i];
            assert(pmic_init() == -EIO);
            readback_corrupt = readback_fail = -1; poll(); assert_pending(0x40000000);
        }
    }
    reset(); regs[6] = 0x40; assert(pmic_init() == 0);
    assert(history[0].charge == 6 && latest.charge == 5 && latest.flags == 0x40000000);
    assert(regs[0x12] == 0x4b && regs[0x13] == 4 && regs[0x14] == 0 &&
           regs[0x15] == 0x18 && regs[0x17] == 0x90 && regs[0x1d] == 0xe0);
    regs[6] = 0x40; poll(); poll(); assert_pending(0x40000000);
    assert(pmic_init() == 0); assert(latest.charge == 5);
    regs[6] = 0x40; post_verify_flag = 0x40; assert(pmic_init() == 0);
    assert(latest.charge == 6); poll(); assert_pending(0x40000000);
    reset(); regs[6] = 0x60; assert(pmic_init() == 0); assert_pending(0x60000000);
    regs[0] = 0; poll(); regs[0] = 1; poll(); assert(latest.charge == 5);
    puts("PASS: watchdog pending until complete successful init readback; six failed/mismatched registers rejected; postpoll/later fault re-arms; profile unchanged");
}
static void test_ldo_history(void)
{
    reset(); regs[6] = 0x10; poll(); assert(latest.charge == 6);
    for (unsigned i = 0; i < 4; ++i) {
        poll(); assert(latest.charge == 5 && latest.flags == 0x10000000);
        assert(!(latest.reasons & synoring_PowerReason_POWER_REASON_LDO_OCP_EVENT));
        assert(latest.reasons & synoring_PowerReason_POWER_REASON_CE_UNKNOWN);
    }
    puts("PASS: LDO OCP historical only after event; recovery/current unknown, not measured charging");
}
int main(int argc, char **argv)
{
    if (argc == 2) {
        if (!strcmp(argv[1], "safety-persistence")) test_safety_persistence();
        else if (!strcmp(argv[1], "safety-recovery")) test_safety_recovery();
        else if (!strcmp(argv[1], "watchdog-verification")) test_watchdog_verification();
        else if (!strcmp(argv[1], "ldo-history")) test_ldo_history();
        else assert(false);
        return 0;
    }
    test_rc_and_cache(); test_states(); test_boot_and_record(); test_nvs_gate();
    puts("PASS: production PMIC owner/RC/cache/partial/stale/state/boot/CRC/NVS gate");
    return 0;
}
