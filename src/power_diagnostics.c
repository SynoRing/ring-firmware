#include "power_diagnostics.h"
#include "devclock.h"
#include "pmic.h"
#include <zephyr/kernel.h>
#include <zephyr/init.h>
#include <zephyr/settings/settings.h>
#include <zephyr/sys/printk.h>
#include <helpers/nrfx_reset_reason.h>
#include <hal/nrf_gpio.h>
#include <errno.h>
#include <string.h>

static synoring_BootDiagnostics boot;
static struct power_diag_sample latest, history[POWER_DIAG_HISTORY_COUNT];
static struct power_diag_fault_state faults; /* PMIC mutex, separate from cached samples. */
static unsigned history_head, history_count;
static synoring_PowerCheckpoint checkpoint;
static struct power_diag_gate write_gate;
static bool power_transition;
K_MUTEX_DEFINE(diag_cache_lock);

/* Before GPIO drivers/application clear sticky evidence. No services or I/O.
 * This is application evidence only: the unmodified bootloader runs first. */
static int capture_boot(void)
{
    boot.resetreas_raw = nrfx_reset_reason_get();
    boot.resetreas_valid = true;
    boot.gpio_latch_p0 = NRF_P0->LATCH;
    boot.gpio_latch_valid_mask = 1;
#if defined(NRF_P1)
    boot.gpio_latch_p1 = NRF_P1->LATCH;
    boot.gpio_latch_valid_mask |= 2;
#endif
    boot.capture_stage = synoring_BootCaptureStage_BOOT_CAPTURE_EARLY_APPLICATION;
    nrfx_reset_reason_clear(boot.resetreas_raw);
    NRF_P0->LATCH = boot.gpio_latch_p0;
#if defined(NRF_P1)
    NRF_P1->LATCH = boot.gpio_latch_p1;
#endif
    return 0;
}
SYS_INIT(capture_boot, PRE_KERNEL_1, 0);

void power_diagnostics_capture_locked(power_diag_read_fn read_reg)
{
    /* PMIC transaction mutex serializes all calls; cache lock never covers I2C. */
    struct power_diag_sample next;
    bool safety_pending = faults.safety_fault_unresolved;
    bool config_pending = faults.configuration_unverified;
    power_diag_collect(&next, &latest, &faults, read_reg, devclock_us());
    next.end_us = devclock_us();
    k_mutex_lock(&diag_cache_lock, K_FOREVER);
    latest = next;
    history[history_head] = next;
    history_head = (history_head + 1) % POWER_DIAG_HISTORY_COUNT;
    if (history_count < POWER_DIAG_HISTORY_COUNT) ++history_count;
    k_mutex_unlock(&diag_cache_lock);
    if (next.raw[6] & 0x20)
        printk("[power-diag] seq=%u safety pending: FLAG3 event; recovery needs observed VIN cycle (/CE unknown)\n", next.seq);
    else if (safety_pending && !faults.safety_fault_unresolved)
        printk("[power-diag] seq=%u safety pending cleared: observed VIN valid/not-valid/valid; history retained\n", next.seq);
    if (!config_pending && faults.configuration_unverified)
        printk("[power-diag] seq=%u configuration unverified: watchdog event; full init readback required\n", next.seq);
    if (next.raw[6] & 0x10)
        printk("[power-diag] seq=%u LDO OCP event: recovery/current level unknown; retained in history\n", next.seq);
}

void power_diagnostics_configuration_verified_locked(void)
{
    /* Serialized with captures by PMIC mutex. Apply evidence now, not as a
     * sticky 'verified' flag that could accidentally clear a later event. The
     * published snapshot remains immutable until the following capture. */
    faults.configuration_unverified = false;
    printk("[power-diag] after seq=%u configuration verified: complete init readback; later events not acknowledged\n", latest.seq);
}

void power_diagnostics_get(synoring_PowerDiagnostics *out)
{
    k_mutex_lock(&diag_cache_lock, K_FOREVER);
    power_diag_to_wire(&latest, out);
    out->has_boot = true;
    out->boot = boot;
    k_mutex_unlock(&diag_cache_lock);
}
void power_diagnostics_boot_get(synoring_BootDiagnostics *out)
{
    k_mutex_lock(&diag_cache_lock, K_FOREVER);
    *out = boot;
    k_mutex_unlock(&diag_cache_lock);
}
bool power_diagnostics_cached_register(unsigned slot, uint8_t *value)
{
    k_mutex_lock(&diag_cache_lock, K_FOREVER);
    bool valid = slot < POWER_DIAG_REG_COUNT && power_diag_fresh(&latest, devclock_us()) &&
        (latest.valid_mask & (1U << slot));
    if (valid) *value = latest.raw[slot];
    k_mutex_unlock(&diag_cache_lock);
    return valid;
}
void power_diagnostics_dump(const char *tag)
{
    synoring_PowerDiagnostics d;
    power_diagnostics_get(&d);
    printk("[pmic] %s cached seq=%u valid=%03x history=%08x complete=%d:",
           tag, d.sample_seq, d.register_valid_mask, d.flags_since_boot, d.history_complete);
    for (unsigned i = 0; i < POWER_DIAG_REG_COUNT; ++i) {
        if (d.register_valid_mask & (1U << i))
            printk(" %02x=%02x", power_diag_registers[i], d.raw_registers.bytes[i]);
        else printk(" %02x=ERR", power_diag_registers[i]);
    }
    printk("\n");
}
size_t power_diagnostics_history(struct power_diag_sample *out, size_t capacity)
{
    k_mutex_lock(&diag_cache_lock, K_FOREVER);
    size_t count = MIN(capacity, history_count);
    for (size_t i = 0; i < count; ++i)
        out[i] = history[(history_head + POWER_DIAG_HISTORY_COUNT - count + i) % POWER_DIAG_HISTORY_COUNT];
    k_mutex_unlock(&diag_cache_lock);
    return count;
}

void power_diagnostics_action(synoring_PowerAction action, synoring_PowerActionOutcome outcome, int error)
{
    if ((unsigned)action > synoring_PowerAction_POWER_REBOOT_HARD) return;
    k_mutex_lock(&diag_cache_lock, K_FOREVER);
    checkpoint.boot_id = devclock_boot_id();
    checkpoint.checkpoint_seq = checkpoint.checkpoint_seq == UINT32_MAX ? 1 : checkpoint.checkpoint_seq + 1;
    checkpoint.t_dev_us = devclock_us();
    checkpoint.kind = synoring_PowerCheckpointKind_POWER_CHECKPOINT_POWER_ACTION;
    /* New diagnostic action enum deliberately offsets legacy action by one. */
    checkpoint.power_action = (synoring_DiagnosticPowerAction)((unsigned)action + 1);
    checkpoint.action_outcome = outcome;
    checkpoint.action_error = outcome == synoring_PowerActionOutcome_POWER_ACTION_OUTCOME_FAILED ? error : 0;
    k_mutex_unlock(&diag_cache_lock);
    printk("[power-diag] action=%u outcome=%u error=%d (RAM, not forced to flash)\n",
           (unsigned)action + 1, (unsigned)outcome, error);
}

void power_diagnostics_quiesce(bool quiesce)
{
    pmic_transaction_begin();
    k_mutex_lock(&diag_cache_lock, K_FOREVER);
    power_transition = quiesce;
    k_mutex_unlock(&diag_cache_lock);
    pmic_transaction_end();
}

static int load_diag(const char *name, size_t len, settings_read_cb read_cb, void *arg)
{
    if (strcmp(name, "v1")) return -ENOENT;
    if (len != POWER_DIAG_RECORD_SIZE) return -EINVAL;
    uint8_t record[POWER_DIAG_RECORD_SIZE];
    if (read_cb(arg, record, sizeof(record)) != (int)sizeof(record)) return -EIO;
    synoring_PowerCheckpoint previous;
    if (!power_diag_record_decode(record, len, &previous)) return -EINVAL;
    k_mutex_lock(&diag_cache_lock, K_FOREVER);
    if (previous.boot_id != devclock_boot_id()) {
        boot.previous_checkpoint = previous;
        boot.has_previous_checkpoint = true;
    }
    k_mutex_unlock(&diag_cache_lock);
    return 0;
}
SETTINGS_STATIC_HANDLER_DEFINE(power_diag, "diag", NULL, load_diag, NULL, NULL);

void power_diagnostics_checkpoint_tick(const synoring_SupplyMonitor *supply)
{
    uint8_t record[POWER_DIAG_RECORD_SIZE];
    /* Lock order: PMIC transaction -> cache; flash is outside the cache lock.
     * No rail-changing PMIC command can overlap this best-effort stable write. */
    pmic_transaction_begin();
    k_mutex_lock(&diag_cache_lock, K_FOREVER);
    bool allowed = power_diag_write_allowed(&write_gate, &latest, supply, devclock_us());
    bool save = !power_transition && devclock_boot_id() && allowed;
    if (save) {
        write_gate.attempted = true; /* Including ENOSPC/I/O errors: no retry storm. */
        if (!checkpoint.checkpoint_seq) {
            checkpoint.boot_id = devclock_boot_id();
            checkpoint.checkpoint_seq = 1;
            checkpoint.t_dev_us = devclock_us();
            checkpoint.kind = synoring_PowerCheckpointKind_POWER_CHECKPOINT_RUNNING;
        }
        power_diag_record_encode(record, &checkpoint, &latest);
    }
    k_mutex_unlock(&diag_cache_lock);
    if (save) {
        /* One CRC/versioned key; the settings store commits its metadata
         * last. Never erase, migrate legacy keys, or claim durable success
         * when settings fails. */
        int rc = settings_save_one("diag/v1", record, sizeof(record));
        printk("[power-diag] checkpoint save rc=%d (one attempt/boot)\n", rc);
    }
    pmic_transaction_end();
}
