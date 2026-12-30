#include "power_diagnostics.h"
#include "battery_warning.h"
#include <string.h>
#include <limits.h>

#define REASON(x) synoring_PowerReason_POWER_REASON_##x
#define INPUT(x) synoring_PowerInputState_POWER_INPUT_##x
#define CHARGE(x) synoring_PowerChargeState_POWER_CHARGE_##x
const uint8_t power_diag_registers[POWER_DIAG_REG_COUNT] = {
    0x00, 0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x17, 0x35, 0x36, 0x37
};
static uint32_t next_seq(uint32_t n) { return n == UINT32_MAX ? 1 : n + 1; }

static void update_faults(struct power_diag_fault_state *f, const struct power_diag_sample *n)
{
    if (n->raw[6] & 0x40) f->configuration_unverified = true;
    if (n->raw[6] & 0x20) {
        /* A new event wins over any exit/re-entry in this same sample. */
        f->safety_fault_unresolved = true;
        f->safety_vin_valid_seen = n->input == INPUT(VALID);
        f->safety_vin_exit_seen = false;
    } else if (f->safety_fault_unresolved) {
        /* STAT0 must establish VIN and FLAG3 must not have lost a recurrence.
         * On uncertainty discard cycle evidence, NEVER the pending fault. */
        if ((n->valid_mask & 0x41) != 0x41) {
            f->safety_vin_valid_seen = f->safety_vin_exit_seen = false;
        } else if (n->input == INPUT(NOT_VALID)) {
            if (f->safety_vin_valid_seen) f->safety_vin_exit_seen = true;
        } else if (n->input == INPUT(VALID)) {
            if (f->safety_vin_exit_seen) {
                f->safety_fault_unresolved = false;
                f->safety_vin_exit_seen = false;
            }
            f->safety_vin_valid_seen = true;
        }
    }
    /* No /CE observation exists. Configuration readback cannot reset a safety
     * latch, and VIN cycling cannot verify watchdog-reset charging parameters.
     * LDO OCP has no sampled live/recovery bit: retain history, not a live latch. */
}

void power_diag_collect(struct power_diag_sample *n, const struct power_diag_sample *p,
                        struct power_diag_fault_state *faults,
                        power_diag_read_fn read_reg, uint64_t start_us)
{
    *n = (struct power_diag_sample){0};
    n->start_us = start_us;
    n->seq = next_seq(p->seq);
    n->flags = p->flags;
    n->error_count = p->error_count;
    n->history_complete = p->seq ? p->history_complete : true;
    for (unsigned i = 0; i < POWER_DIAG_REG_COUNT; ++i) {
        uint8_t value = 0;
        int rc = read_reg(power_diag_registers[i], &value);
        if (rc) {
            if (!n->error) n->error = rc;
            if (n->error_count != UINT32_MAX) ++n->error_count;
            if (i >= 3 && i <= 6) n->history_complete = false;
        } else {
            n->raw[i] = value;
            n->valid_mask |= 1U << i;
            if (i >= 3 && i <= 6) n->flags |= (uint32_t)value << (8 * (i - 3));
        }
    }
    /* Invalid slots remain zero but are never interpreted without their mask. */
    uint8_t s0 = n->raw[0], s1 = n->raw[1], s2 = n->raw[2];
    uint32_t r = REASON(CE_UNKNOWN);
    n->input = INPUT(UNKNOWN);
    if (n->valid_mask & 1) {
        n->input = s0 & 1 ? INPUT(VALID) : INPUT(NOT_VALID);
        if (!(s0 & 1)) r |= REASON(NO_VALID_INPUT);
    }
    if (s0 & 0x02) r |= REASON(THERMAL_REGULATION);
    if (s0 & 0x04) r |= REASON(VIN_DPM);
    if (s0 & 0x08) r |= REASON(DPPM);
    if (s0 & 0x10) r |= REASON(INPUT_CURRENT_LIMIT);
    if (s0 & 0x20) r |= REASON(DONE_REPORTED);
    if (s0 & 0x40) r |= REASON(CV_REPORTED);
    if (s1 & 0x01) r |= REASON(TS_HOT);
    if (s1 & 0x02) r |= REASON(TS_WARM);
    if (s1 & 0x04) r |= REASON(TS_COOL);
    if (s1 & 0x08) r |= REASON(TS_COLD);
    if (s1 & 0x10) r |= REASON(BAT_UVLO);
    if (s1 & 0x20) r |= REASON(BAT_OCP);
    if (s1 & 0x80) r |= REASON(VIN_OVP);
    if (s2 & 0x01) r |= REASON(TS_OPEN);
    if (n->raw[7] & 0x80) r |= REASON(TS_ENABLED);
    if (!(n->valid_mask & (1U << 7))) r |= REASON(TS_CONFIG_UNKNOWN);
    if (n->raw[10] & 0x01) r |= REASON(CHARGER_DISABLED);
    if (n->raw[6] & 0x20) r |= REASON(SAFETY_TIMER_EVENT);
    if (n->raw[6] & 0x40) r |= REASON(I2C_WATCHDOG_EVENT);
    if (n->raw[6] & 0x10) r |= REASON(LDO_OCP_EVENT);
    if (n->error) r |= REASON(IO_ERROR);
    if (!n->history_complete) r |= REASON(HISTORY_INCOMPLETE);
    n->reasons = r;
    update_faults(faults, n);
    if (n->input == INPUT(NOT_VALID)) n->charge = CHARGE(NO_VALID_INPUT);
    else if ((r & (REASON(CHARGER_DISABLED) | REASON(TS_OPEN))) ||
             ((r & REASON(TS_ENABLED)) && (r & (REASON(TS_HOT) | REASON(TS_COLD)))))
        n->charge = CHARGE(INHIBITED);
    else if (faults->safety_fault_unresolved || faults->configuration_unverified ||
             (r & (REASON(BAT_OCP) | REASON(VIN_OVP) | REASON(LDO_OCP_EVENT))))
        n->charge = CHARGE(FAULT_UNRESOLVED);
    else if ((n->valid_mask & 0x487) != 0x487) n->charge = CHARGE(UNKNOWN);
    else if (r & REASON(DONE_REPORTED)) n->charge = CHARGE(DONE_REPORTED);
    else if (r & REASON(CV_REPORTED)) n->charge = CHARGE(CV_REPORTED);
    else n->charge = CHARGE(POSSIBLE_CHARGING);
    bool changed = !p->seq || n->input != p->input || n->charge != p->charge ||
        n->reasons != p->reasons || n->valid_mask != p->valid_mask || n->error != p->error ||
        n->flags != p->flags || n->history_complete != p->history_complete;
    n->transition_seq = changed ? next_seq(p->transition_seq) : p->transition_seq;
}

void power_diag_to_wire(const struct power_diag_sample *s, synoring_PowerDiagnostics *out)
{
    *out = (synoring_PowerDiagnostics)synoring_PowerDiagnostics_init_zero;
    out->schema_version = 1;
    out->sample_seq = s->seq;
    out->t_dev_us = s->start_us;
    out->t_dev_end_us = s->end_us;
    out->raw_presence = s->seq ? synoring_PowerRawPresence_POWER_RAW_FULL :
                                 synoring_PowerRawPresence_POWER_RAW_OMITTED;
    if (s->seq) {
        out->raw_registers.size = POWER_DIAG_REG_COUNT;
        memcpy(out->raw_registers.bytes, s->raw, POWER_DIAG_REG_COUNT);
    }
    out->register_valid_mask = s->valid_mask;
    out->io_error = s->error;
    out->io_error_count = s->error_count;
    out->flags_since_boot = s->flags;
    out->history_complete = s->history_complete;
    out->input_state = s->input;
    out->charge_state = s->charge;
    out->reason_mask = s->reasons;
    out->transition_seq = s->transition_seq;
}

bool power_diag_fresh(const struct power_diag_sample *s, uint64_t now)
{
    return s->seq && now >= s->end_us && now - s->end_us <= POWER_DIAG_FRESH_US;
}

bool power_diag_write_allowed(struct power_diag_gate *g, const struct power_diag_sample *s,
                              const synoring_SupplyMonitor *v, uint64_t now)
{
    /* Stronger than charge-state gating: no faults/uncertain reads or low VDD.
     * 30 min uptime + one attempt/boot bounds wear even across reset loops. */
    bool safe = power_diag_fresh(s, now) && s->valid_mask == 0x7ff && !s->error &&
        s->input == INPUT(VALID) && !(s->raw[1] & 0xb0) &&
        !(s->reasons & (REASON(SAFETY_TIMER_EVENT) | REASON(I2C_WATCHDOG_EVENT) |
                       REASON(LDO_OCP_EVENT))) &&
        v->supply_valid && v->supply_mv >= BATTERY_RECOVER_MV && !v->low &&
        v->pmic_valid && !v->pmic_uvlo;
    if (!safe || (g->tracking && (s->end_us < g->last_sample_us ||
                                  s->end_us - g->last_sample_us > POWER_DIAG_FRESH_US)))
        g->tracking = false;
    if (!safe) return false;
    if (g->last_seq == s->seq) return false; /* Duplicate cache reads don't build a window. */
    g->last_seq = s->seq;
    g->last_sample_us = s->end_us;
    if (!g->tracking) { g->tracking = true; g->stable_since_us = s->end_us; }
    return !g->attempted && now >= POWER_DIAG_MIN_BOOT_US &&
        s->end_us - g->stable_since_us >= POWER_DIAG_STABLE_US;
}

static void put_le(uint8_t *p, uint64_t v, unsigned n)
{ for (unsigned i = 0; i < n; ++i) p[i] = (uint8_t)(v >> (8 * i)); }
static uint64_t get_le(const uint8_t *p, unsigned n)
{
    uint64_t v = 0;
    for (unsigned i = 0; i < n; ++i) v |= (uint64_t)p[i] << (8 * i);
    return v;
}
static uint32_t record_crc(const uint8_t *p, size_t n)
{
    uint32_t crc = UINT32_MAX;
    while (n--) {
        crc ^= *p++;
        for (unsigned i = 0; i < 8; ++i) crc = (crc >> 1) ^ (0xedb88320U & (0U - (crc & 1)));
    }
    return ~crc;
}
void power_diag_record_encode(uint8_t r[POWER_DIAG_RECORD_SIZE],
                              const synoring_PowerCheckpoint *c, const struct power_diag_sample *s)
{
    memset(r, 0, POWER_DIAG_RECORD_SIZE);
    memcpy(r, "PDG1", 4); put_le(r + 4, 1, 2); put_le(r + 6, POWER_DIAG_RECORD_SIZE, 2);
    put_le(r + 8, c->boot_id, 8); put_le(r + 16, c->checkpoint_seq, 4);
    r[20] = c->kind; r[21] = c->power_action; r[22] = c->action_outcome;
    put_le(r + 24, c->t_dev_us, 8); put_le(r + 32, (uint32_t)c->action_error, 4);
    put_le(r + 36, s->seq, 4); put_le(r + 40, s->flags, 4); put_le(r + 44, s->valid_mask, 4);
    put_le(r + 48, s->end_us, 8); memcpy(r + 56, s->raw, POWER_DIAG_REG_COUNT);
    r[67] = s->history_complete; put_le(r + 68, s->reasons, 4);
    put_le(r + 72, s->transition_seq, 4); put_le(r + 76, record_crc(r, 76), 4);
}
bool power_diag_record_decode(const uint8_t *r, size_t len, synoring_PowerCheckpoint *out)
{
    if (len != POWER_DIAG_RECORD_SIZE || memcmp(r, "PDG1", 4) || get_le(r + 4, 2) != 1 ||
        get_le(r + 6, 2) != POWER_DIAG_RECORD_SIZE || get_le(r + 76, 4) != record_crc(r, 76) ||
        !get_le(r + 8, 8) || !get_le(r + 16, 4) || r[20] < 1 || r[20] > 3 ||
        r[21] > 4 || r[22] > 4 || r[23] || r[67] > 1 || (get_le(r + 44, 4) & ~0x7ffU))
        return false;
    if ((r[20] != 3 && (r[21] || r[22] || get_le(r + 32, 4))) ||
        (r[20] == 3 && (!r[21] || !r[22])) ||
        (r[22] != 3 && get_le(r + 32, 4))) return false;
    *out = (synoring_PowerCheckpoint)synoring_PowerCheckpoint_init_zero;
    out->boot_id = get_le(r + 8, 8); out->checkpoint_seq = get_le(r + 16, 4);
    out->t_dev_us = get_le(r + 24, 8); out->kind = (synoring_PowerCheckpointKind)r[20];
    out->power_action = (synoring_DiagnosticPowerAction)r[21];
    out->action_outcome = (synoring_PowerActionOutcome)r[22];
    out->action_error = (int32_t)(uint32_t)get_le(r + 32, 4);
    out->source = synoring_PowerCheckpointSource_POWER_CHECKPOINT_SOURCE_NVS;
    return true;
}
