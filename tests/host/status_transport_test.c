#include "status_transport.h"
#include "proto_io.h"
#include <assert.h>
#include <errno.h>
#include <limits.h>
#include <string.h>
#include <stdio.h>

static synoring_DeviceStatus source;
static unsigned fills;
static uint16_t fill(uint8_t *out, uint16_t capacity)
{
    ++fills; size_t size = 0;
    return proto_encode(synoring_DeviceStatus_fields, &source, out, capacity, &size) ? (uint16_t)size : 0;
}
static uint16_t fail_fill(uint8_t *out, uint16_t capacity)
{ (void)out; (void)capacity; return 0; }
static void maximum(void)
{
    source = (synoring_DeviceStatus)synoring_DeviceStatus_init_zero;
    source.battery_pct = UINT32_MAX; source.charging = true;
    memset(source.fw_version, 'X', sizeof(source.fw_version) - 1);
    source.uptime_ms = UINT64_MAX; source.rssi_dbm = INT32_MIN; source.streaming = true;
    source.odr_hz = source.accel_fs_g = source.gyro_fs_dps = source.batch_size = UINT32_MAX;
    source.profile = synoring_StreamProfile_PROFILE_CUSTOM;
    source.conn_interval_us = source.conn_latency = source.phy = source.drops = UINT32_MAX;
    source.has_power = true;
    source.power = (synoring_PowerState){synoring_WakeReason_WAKE_UNKNOWN, synoring_PowerAction_POWER_REBOOT_HARD, true};
    source.vin_present = source.charge_done = true;
    source.has_supply_monitor = true;
    source.supply_monitor = (synoring_SupplyMonitor){UINT32_MAX, true, true, true, true, UINT32_MAX};
    source.has_touch_config = true;
    synoring_TouchConfig *tc = &source.touch_config;
    tc->enter_threshold = tc->hold_threshold = tc->noise_floor = UINT32_MAX;
    tc->release_ms = tc->sensitivity = UINT32_MAX;
    source.touch_config.electrode_sensitivity_offset_count = 6;
    source.touch_config.electrode_gain_pct_count = 6;
    for (int i = 0; i < 6; i++) {
        source.touch_config.electrode_sensitivity_offset[i] = INT8_MIN;
        source.touch_config.electrode_gain_pct[i] = UINT16_MAX;
    }
    source.boot_id = UINT64_MAX;
    source.orientation = true;
    source.has_power_diagnostics = true;
    synoring_PowerDiagnostics *d = &source.power_diagnostics;
    d->schema_version = d->sample_seq = d->register_valid_mask = d->io_error_count = UINT32_MAX;
    d->flags_since_boot = d->reason_mask = d->transition_seq = UINT32_MAX;
    d->t_dev_us = d->t_dev_end_us = UINT64_MAX;
    d->raw_registers.size = 11; memset(d->raw_registers.bytes, 255, 11);
    d->io_error = INT32_MIN; d->history_complete = true;
    d->input_state = synoring_PowerInputState_POWER_INPUT_NOT_VALID;
    d->charge_state = synoring_PowerChargeState_POWER_CHARGE_FAULT_UNRESOLVED;
    d->raw_presence = synoring_PowerRawPresence_POWER_RAW_FULL;
    d->has_boot = true;
    synoring_BootDiagnostics *b = &d->boot;
    b->resetreas_raw = b->gpio_latch_p0 = b->gpio_latch_p1 = b->gpio_latch_valid_mask = UINT32_MAX;
    b->resetreas_valid = b->has_previous_checkpoint = true;
    b->capture_stage = synoring_BootCaptureStage_BOOT_CAPTURE_LATE_APPLICATION;
    synoring_PowerCheckpoint *c = &b->previous_checkpoint;
    c->boot_id = c->t_dev_us = UINT64_MAX; c->checkpoint_seq = UINT32_MAX;
    c->kind = synoring_PowerCheckpointKind_POWER_CHECKPOINT_POWER_ACTION;
    c->power_action = synoring_DiagnosticPowerAction_DIAGNOSTIC_POWER_ACTION_REBOOT_HARD;
    c->action_outcome = synoring_PowerActionOutcome_POWER_ACTION_OUTCOME_CANCELLED;
    c->action_error = INT32_MIN; c->source = synoring_PowerCheckpointSource_POWER_CHECKPOINT_SOURCE_NVS;
}
int main(void)
{
    maximum();
    struct { uint8_t data[synoring_DeviceStatus_size]; uint8_t guard; } out;
    out.guard = 0xa5;
    size_t size = 0;
    assert(proto_encode(synoring_DeviceStatus_fields, &source, out.data, sizeof(out.data), &size));
    /* Repeated fields are sized for the unpacked form but sent packed, so the
     * largest real message is below synoring_DeviceStatus_size. */
    assert(size == 392 && size <= sizeof(out.data) && out.guard == 0xa5);
    assert(!proto_encode(synoring_DeviceStatus_fields, &source, out.data, 391, &size));
    synoring_DeviceStatus s = source, decoded;
    assert(!status_encode_notify(&s, sizeof(out.data), out.data, sizeof(out.data), &size));
    assert(s.has_power_diagnostics && s.power_diagnostics.sample_seq == UINT32_MAX);
    assert(proto_decode(synoring_DeviceStatus_fields, &decoded, out.data, size));
    assert(decoded.has_power_diagnostics && !decoded.power_diagnostics.raw_registers.size &&
           decoded.power_diagnostics.raw_presence == 1 && !decoded.power_diagnostics.has_boot);
    assert(decoded.power_diagnostics.register_valid_mask == UINT32_MAX);
    s = source;
    assert(!status_encode_notify(&s, 244, out.data, sizeof(out.data), &size));
    assert(!s.has_power_diagnostics && size == 222); /* MTU247: fallback */
    s = source;
    assert(!status_encode_notify(&s, 222, out.data, sizeof(out.data), &size) && size == 222);
    s = source;
    assert(status_encode_notify(&s, 20, out.data, sizeof(out.data), &size) == -EMSGSIZE && !size);
    assert(out.guard == 0xa5);
    s = source;
    assert(status_encode_notify(&s, 244, out.data, 16, &size) == -ENOBUFS && !size);
    uint8_t original[392]; assert(fill(original, sizeof(original)) == 392);
    struct status_blob cache = {0}; uint8_t result[392]; fills = 0;
    assert(status_blob_read(&cache, fill, result, 20, 1, 0) == -ESTALE);
    assert(status_blob_read(&cache, fill, result, 20, 0, 0) == 20 && fills == 1);
    source.battery_pct = 1; source.power_diagnostics.sample_seq = 123;
    for (unsigned offset = 20; offset < sizeof(result); offset += 20) {
        unsigned remain = sizeof(result) - offset;
        assert(status_blob_read(&cache, fill, result + offset, 20, offset, offset) == (int)(remain < 20 ? remain : 20));
    }
    assert(fills == 1 && !memcmp(original, result, sizeof(result)));
    assert(status_blob_read(&cache, fill, result, 20, 392, 1000) == 0);
    assert(status_blob_read(&cache, fill, result, 20, 393, 1000) == -EINVAL);
    assert(status_blob_read(&cache, fill, result, 20, 20, STATUS_READ_TTL_MS) == -ESTALE);
    assert(status_blob_read(&cache, fill, result, 392, 0, STATUS_READ_TTL_MS) > 0 && fills == 2);
    assert(proto_decode(synoring_DeviceStatus_fields, &decoded, result, cache.size));
    assert(decoded.battery_pct == 1 && decoded.power_diagnostics.sample_seq == 123);
    cache.valid = false; /* connection disconnect/new lifetime */
    assert(status_blob_read(&cache, fill, result, 20, 20, STATUS_READ_TTL_MS) == -ESTALE);
    assert(status_blob_read(&cache, fail_fill, result, 20, 0, 0) == -EIO && !cache.valid);
    puts("PASS: nanopb 392-byte max/guard, compact/omitted MTU fallback, immutable long read");
    return 0;
}
