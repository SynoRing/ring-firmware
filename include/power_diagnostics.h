#ifndef SYNORING_POWER_DIAGNOSTICS_H
#define SYNORING_POWER_DIAGNOSTICS_H
#include "synoring.pb.h"
#include <stddef.h>
#include <stdint.h>
#include <stdbool.h>

#define POWER_DIAG_REG_COUNT 11
#define POWER_DIAG_HISTORY_COUNT 16
#define POWER_DIAG_RECORD_SIZE 80
#define POWER_DIAG_FRESH_US 2500000ULL
#define POWER_DIAG_STABLE_US 60000000ULL
#define POWER_DIAG_MIN_BOOT_US 1800000000ULL

/* Compact RAM sample: boot evidence is stored once, never in every ring entry. */
struct power_diag_sample {
    uint64_t start_us, end_us;
    uint32_t seq, transition_seq, valid_mask, error_count, flags, reasons;
    int32_t error;
    uint8_t raw[POWER_DIAG_REG_COUNT];
    bool history_complete;
    synoring_PowerInputState input;
    synoring_PowerChargeState charge;
};
struct power_diag_gate {
    uint64_t stable_since_us, last_sample_us;
    uint32_t last_seq;
    bool tracking, attempted;
};
/* Internal current-boot recovery evidence, NOT wire fields or flag history.
 * Owned by the PMIC transaction mutex; never inferred from a zero RC byte. */
struct power_diag_fault_state {
    bool safety_fault_unresolved;
    bool configuration_unverified;
    bool safety_vin_valid_seen, safety_vin_exit_seen;
};
extern const uint8_t power_diag_registers[POWER_DIAG_REG_COUNT];
typedef int (*power_diag_read_fn)(uint8_t reg, uint8_t *value);

/* Pure functions shared by target and fake-I2C/record tests. */
void power_diag_collect(struct power_diag_sample *next, const struct power_diag_sample *prev,
                        struct power_diag_fault_state *faults,
                        power_diag_read_fn read_reg, uint64_t start_us);
void power_diag_to_wire(const struct power_diag_sample *sample, synoring_PowerDiagnostics *out);
bool power_diag_fresh(const struct power_diag_sample *sample, uint64_t now_us);
bool power_diag_write_allowed(struct power_diag_gate *gate, const struct power_diag_sample *s,
                              const synoring_SupplyMonitor *supply, uint64_t now_us);
void power_diag_record_encode(uint8_t record[POWER_DIAG_RECORD_SIZE],
                              const synoring_PowerCheckpoint *checkpoint,
                              const struct power_diag_sample *sample);
bool power_diag_record_decode(const uint8_t *record, size_t len, synoring_PowerCheckpoint *out);

/* Runtime: all thread-context APIs, except the internal SYS_INIT boot hook. */
void power_diagnostics_capture_locked(power_diag_read_fn read_reg); /* PMIC mutex held */
/* Call only after complete successful init configuration readback, BEFORE its
 * post-init capture. Does not acknowledge events first observed by that capture. */
void power_diagnostics_configuration_verified_locked(void); /* PMIC mutex held */
void power_diagnostics_get(synoring_PowerDiagnostics *out);
void power_diagnostics_boot_get(synoring_BootDiagnostics *out);
bool power_diagnostics_cached_register(unsigned slot, uint8_t *value);
void power_diagnostics_dump(const char *tag);
size_t power_diagnostics_history(struct power_diag_sample *out, size_t capacity);
void power_diagnostics_action(synoring_PowerAction action, synoring_PowerActionOutcome outcome, int error);
/* Wait out an in-flight diagnostic flash write, then block new ones before a
 * power handoff. Release only on cancellation/failure, not armed SHIP/reset. */
void power_diagnostics_quiesce(bool quiesce);
void power_diagnostics_checkpoint_tick(const synoring_SupplyMonitor *supply);
#endif
