#include <zephyr/kernel.h>
#include <zephyr/sys/printk.h>
#include <zephyr/drivers/gpio.h>
#include <string.h>
#include <helpers/nrfx_reset_reason.h>
#include <zephyr/dfu/mcuboot.h>
#include "proto_io.h"
#include "synoring.pb.h"
#include "imu.h"
#include "ble_service.h"
#include "touch.h"
#include "touch_tx.h"
#include "pmic.h"
#include "battery_monitor.h"
#include "devclock.h"
#include "devinfo.h"
#include "stream_profile.h"
#include "motion_gate.h"
#include "power.h"
#include "power_diagnostics.h"
#include "status_transport.h"
#include "devlog.h"
#include "brownout_trace.h"
#include "recovery.h"
#include <app_version.h>
#include <errno.h>
static K_SEM_DEFINE(boot_ready, 0, 2);

/* Host-interrupt from the MBR3 (active low); the pin comes from the board dts. */
static const struct gpio_dt_spec hi_pin = GPIO_DT_SPEC_GET(DT_NODELABEL(touch), hi_gpios);
static struct gpio_callback hi_cb_data;
static K_SEM_DEFINE(hi_sem, 0, 1);
static bool hi_ready;

static void hi_isr(const struct device *port, struct gpio_callback *cb, uint32_t pins)
{
	ARG_UNUSED(port); ARG_UNUSED(cb); ARG_UNUSED(pins);
	power_activity();
	k_sem_give(&hi_sem);
}

static void hi_init(void)
{
	int ret;

	if (!gpio_is_ready_dt(&hi_pin)) {
		printk("touch HI: gpio not ready\n");
		return;
	}
	/* The pull-up is part of hi-gpios in the dts. */
	ret = gpio_pin_configure_dt(&hi_pin, GPIO_INPUT);
	if (ret) {
		printk("touch HI: configure failed %d (falling back to 200ms poll)\n", ret);
		return;
	}
	ret = gpio_pin_interrupt_configure_dt(&hi_pin, GPIO_INT_EDGE_BOTH);
	if (ret) {
		printk("touch HI: irq configure failed %d (falling back to 200ms poll)\n", ret);
		return;
	}
	gpio_init_callback(&hi_cb_data, hi_isr, BIT(hi_pin.pin));
	ret = gpio_add_callback(hi_pin.port, &hi_cb_data);
	if (ret) {
		printk("touch HI: add_callback failed %d (falling back to 200ms poll)\n", ret);
		return;
	}
	hi_ready = true;
}

/*
 * Touch wake-ups. Polling the MBR3 every 50 ms while subscribed sent 20
 * notifications a second even with no finger near, which kept the radio
 * awake and defeated the motion gate's peripheral latency.
 *
 * - Raw idle frames (below-threshold readings for tuning, displays and
 *   recordings) are still sent every 50 ms, except in the power-saving
 *   pointer stream (a motion-gated CUSTOM profile).
 * - Otherwise the thread sleeps on the HI interrupt. HI only fires when the
 *   MBR3's own threshold is crossed, so this needs the firmware's enter
 *   threshold at or above it, and a finger lingering near the strip keeps
 *   50 ms polling (no further HI edge comes while it presses harder).
 */
static bool touch_raw_idle(void)
{
	return ble_touch_subscribed() && stream_gate_dps() == 0;
}

static bool touch_irq_usable(void)
{
	struct touch_config c;
	return hi_ready && touch_get_config(&c) && c.enter_threshold >= touch_hw_threshold();
}

static k_timeout_t touch_idle_wait(bool near)
{
	if (touch_raw_idle() || near) return K_MSEC(50);
	if (!touch_irq_usable()) return K_MSEC(ble_touch_subscribed() ? 50 : 200);
	return K_MSEC(1000);  /* fallback only; HI wakes the thread */
}

/*
 * main: proto selftest, start-up of the PMIC, IMU, touch and BLE modules, and
 * the IMU / touch streaming threads. The LSM6DSV16BX driver is src/imu.c.
 *
 * There is deliberately no keep-awake thread: a busy-spinning CPU adds
 * several mA of constant draw on a supply rail that can brown out (RESETREAS=0
 * on a spontaneous reset). WFI in the idle thread does NOT block SWD attach;
 * only System OFF does, which the standby path in src/power.c enters and the
 * idle thread never does (CONFIG_PM=n).
 */

static void proto_selftest(void)
{
	synoring_ImuBatch tx = synoring_ImuBatch_init_zero;
	tx.t_dev_us = 1234; tx.odr_hz = 120; tx.seq = 7;
	tx.samples_count = 2;
	tx.samples[0].ax = 100; tx.samples[0].gz = -200;
	tx.samples[1].ay = 32000; tx.samples[1].gx = -32000;

	uint8_t buf[128]; size_t len = 0;
	bool enc = proto_encode(synoring_ImuBatch_fields, &tx, buf, sizeof(buf), &len);

	synoring_ImuBatch rx = synoring_ImuBatch_init_zero;
	bool dec = enc && proto_decode(synoring_ImuBatch_fields, &rx, buf, len);

	bool match = dec && rx.seq == 7 && rx.odr_hz == 120 &&
	             rx.samples_count == 2 &&
	             rx.samples[0].ax == 100 && rx.samples[1].ay == 32000 &&
	             rx.samples[1].gx == -32000;
	printk("[proto] selftest %s (len=%u)\n", match ? "PASS" : "FAIL", (unsigned)len);
}

/* ---- Stream control state ---- */



/* ---- Status / event helpers ---- */
static void fill_status(synoring_DeviceStatus *s)
{
	*s = (synoring_DeviceStatus)synoring_DeviceStatus_init_zero;
	s->boot_id = devclock_boot_id();
	/* Estimate from the cell voltage (battery_soc.h). 0 = unavailable, which
	 * the SDK represents as None: no reading yet, or the PMIC not answering
	 * (the late supply warning does not imply a percentage). */
	s->battery_pct = battery_monitor_percent();
	s->has_power_diagnostics = true;
	power_diagnostics_get(&s->power_diagnostics);
	/* All legacy booleans use the SAME cached poll as field 22. Deprecated
	 * estimate only: /CE and charge current are not measured. */
	const synoring_PowerDiagnostics *d = &s->power_diagnostics;
	uint64_t now = devclock_us();
	bool valid = d->sample_seq && (d->register_valid_mask & 1) && now >= d->t_dev_end_us &&
	             now - d->t_dev_end_us <= POWER_DIAG_FRESH_US;
	s->vin_present = valid && (d->raw_registers.bytes[0] & 1);
	s->charge_done = valid && (d->raw_registers.bytes[0] & 0x20);
	s->charging = s->vin_present && !s->charge_done;
	strncpy(s->fw_version, APP_VERSION_STRING, sizeof(s->fw_version) - 1);
	s->uptime_ms = (uint64_t)k_uptime_get();
	s->rssi_dbm = 0;	/* TODO: real connection RSSI (see ble_service stat_read note) */
	s->odr_hz = imu_get_odr();
	s->accel_fs_g = imu_get_accel_fs();
	s->gyro_fs_dps = imu_get_gyro_fs();
	stream_profile_status(s);
	s->has_power = true; power_fill(&s->power);
	s->has_supply_monitor = true; battery_monitor_fill(&s->supply_monitor);
	/* Align legacy PMIC fields with the very same diagnostic poll; VDD/low
	 * debounce remain the battery monitor's separately sampled cached result. */
	s->supply_monitor.pmic_valid = valid && (d->register_valid_mask & 2);
	s->supply_monitor.pmic_uvlo = s->supply_monitor.pmic_valid && (d->raw_registers.bytes[1] & 0x10);
	struct touch_config tc;
	s->has_touch_config = touch_get_config(&tc);
	s->touch_config.enter_threshold = tc.enter_threshold;
	s->touch_config.hold_threshold = tc.hold_threshold;
	s->touch_config.noise_floor = tc.noise_floor;
	s->touch_config.release_ms = tc.release_ms;
	s->touch_config.sensitivity = tc.sensitivity;
	s->touch_config.electrode_sensitivity_offset_count = TOUCH_ELECTRODES;
	s->touch_config.electrode_gain_pct_count = TOUCH_ELECTRODES;
	for (int i = 0; i < TOUCH_ELECTRODES; i++) {
		s->touch_config.electrode_sensitivity_offset[i] = tc.electrode_offset[i];
		s->touch_config.electrode_gain_pct[i] = tc.electrode_gain[i];
	}
}

static void send_ack(uint32_t req_id, synoring_AckStatus st, const char *detail)
{
	synoring_Event ev = synoring_Event_init_zero;
	ev.which_event = synoring_Event_ack_tag;
	ev.event.ack.req_id = req_id;
	ev.event.ack.status = st;
	if (detail) {
		strncpy(ev.event.ack.detail, detail, sizeof(ev.event.ack.detail) - 1);
	}
	uint8_t buf[96]; size_t l = 0;	/* > synoring_Event_size (80): schema-drift headroom */
	if (proto_encode(synoring_Event_fields, &ev, buf, sizeof(buf), &l)) {
		ble_notify_event(buf, (uint16_t)l);
	} else {
		printk("[ack] encode FAIL\n");
	}
}

static int send_status_notify(void)
{
	synoring_DeviceStatus s; fill_status(&s);
	uint8_t buf[synoring_DeviceStatus_size]; size_t l = 0;
	int rc = status_encode_notify(&s, ble_max_payload(), buf, sizeof(buf), &l);
	if (!rc) rc = ble_notify_status(buf, (uint16_t)l);
	if (rc && rc != -EACCES && rc != -ENOTCONN) printk("[status] notify failed rc=%d\n", rc);
	return rc;
}

/* GATT STATUS read filler injected into ble_service */
static uint16_t status_filler(uint8_t *buf, uint16_t bufsz)
{
	synoring_DeviceStatus s; fill_status(&s);
	size_t l = 0;
	if (!proto_encode(synoring_DeviceStatus_fields, &s, buf, bufsz, &l)) {
		printk("[status] read encode failed (capacity=%u)\n", bufsz);
		return 0;
	}
	return (uint16_t)l;
}

static atomic_t touch_config_busy;
static struct touch_config requested_touch_config;
static uint32_t touch_config_req_id;
static bool touch_recalibrate_requested;

static void apply_touch_config_work(struct k_work *work)
{
    ARG_UNUSED(work);
    const bool recalibrate = touch_recalibrate_requested;
    int rc = power_suspending() ? -EBUSY :
             (recalibrate ? touch_recalibrate() : touch_set_config(&requested_touch_config));
    send_ack(touch_config_req_id, rc == -EBUSY ? synoring_AckStatus_ACK_ERR_BUSY :
             (rc ? synoring_AckStatus_ACK_ERR_INVALID : synoring_AckStatus_ACK_OK),
             !rc ? NULL : (recalibrate ? "touch recalibration failed; reboot"
                                       : "touch config failed; read status or reboot"));
    send_status_notify();
    atomic_clear(&touch_config_busy);
}
static K_WORK_DEFINE(touch_config_work, apply_touch_config_work);

static void on_command(const uint8_t *buf, uint16_t len, uint64_t received_us)
{
	synoring_Command cmd = synoring_Command_init_zero;
	if (!proto_decode(synoring_Command_fields, &cmd, buf, len)) {
		printk("[cmd] decode FAIL\n"); return;
	}
	switch (cmd.which_cmd) {
    case synoring_Command_set_touch_config_tag: {
        const synoring_TouchConfig *p = &cmd.cmd.set_touch_config;
        /* Start from the applied values: an empty per-electrode list keeps
         * them, so a client that only knows the five scalar fields does not
         * wipe a per-electrode calibration. */
        struct touch_config tc;
        (void)touch_get_config(&tc);
        tc.enter_threshold = p->enter_threshold; tc.hold_threshold = p->hold_threshold;
        tc.noise_floor = p->noise_floor; tc.release_ms = p->release_ms;
        tc.sensitivity = p->sensitivity;
        const pb_size_t offsets = p->electrode_sensitivity_offset_count;
        const pb_size_t gains = p->electrode_gain_pct_count;
        bool lists_ok = (!offsets || offsets == TOUCH_ELECTRODES) &&
                        (!gains || gains == TOUCH_ELECTRODES);
        for (int i = 0; lists_ok && i < TOUCH_ELECTRODES; i++) {
            if (offsets) {
                const int32_t v = p->electrode_sensitivity_offset[i];
                lists_ok = v >= -3 && v <= 3;
                tc.electrode_offset[i] = (int8_t)v;
            }
            if (gains) {
                tc.electrode_gain[i] = p->electrode_gain_pct[i];
            }
        }
        struct touch_config scalars = TOUCH_CONFIG_UNIFORM(tc.enter_threshold,
            tc.hold_threshold, tc.noise_floor, tc.release_ms, tc.sensitivity);
        if (!touch_config_valid(&scalars)) {
            send_ack(cmd.req_id, synoring_AckStatus_ACK_ERR_RANGE, "require floor < hold < enter <= 255");
        } else if (!lists_ok || !touch_config_valid(&tc)) {
            send_ack(cmd.req_id, synoring_AckStatus_ACK_ERR_RANGE, "electrodes: 6 values, level 0..3, gain 25..400");
        } else if (!atomic_cas(&touch_config_busy, 0, 1)) {
            send_ack(cmd.req_id, synoring_AckStatus_ACK_ERR_BUSY, "touch calibration busy");
        } else {
            requested_touch_config = tc;
            touch_recalibrate_requested = false;
            touch_config_req_id = cmd.req_id;
            k_work_submit(&touch_config_work);
        }
        break;
    }
    case synoring_Command_recalibrate_touch_tag:
        /* Shares the worker and its busy flag with set_touch_config: both
         * reset the chip and must not overlap. */
        if (!atomic_cas(&touch_config_busy, 0, 1)) {
            send_ack(cmd.req_id, synoring_AckStatus_ACK_ERR_BUSY, "touch calibration busy");
        } else {
            touch_recalibrate_requested = true;
            touch_config_req_id = cmd.req_id;
            k_work_submit(&touch_config_work);
        }
        break;
    case synoring_Command_start_stream_tag:
    case synoring_Command_stop_stream_tag: {
        int rc = stream_start(cmd.which_cmd == synoring_Command_start_stream_tag);
        send_ack(cmd.req_id, rc ? synoring_AckStatus_ACK_ERR_BUSY : synoring_AckStatus_ACK_OK,
                 rc ? "stream unavailable" : NULL);
        break;
    }
    case synoring_Command_set_imu_config_tag: {
        const synoring_SetImuConfig *c = &cmd.cmd.set_imu_config;
        int rc = stream_configure(c->odr_hz, c->accel_fs_g, c->gyro_fs_dps, c->batch_size,
                                  c->orientation);
        send_ack(cmd.req_id, rc ? synoring_AckStatus_ACK_ERR_RANGE : synoring_AckStatus_ACK_OK,
                 rc ? "invalid config or sensor I/O" : NULL);
        break;
    }
    case synoring_Command_set_stream_profile_tag: {
        const synoring_SetStreamProfile *p = &cmd.cmd.set_stream_profile;
        int rc = stream_profile_apply(p->profile, p->has_custom ? &p->custom : NULL, cmd.req_id);
        send_ack(cmd.req_id, rc == -EBUSY ? synoring_AckStatus_ACK_ERR_BUSY :
                 (rc ? synoring_AckStatus_ACK_ERR_RANGE : synoring_AckStatus_ACK_OK),
                 rc ? "profile rejected" : NULL);
        break;
    }
    case synoring_Command_set_device_name_tag: {
        int rc = devinfo_set_name(cmd.cmd.set_device_name.name);
        send_ack(cmd.req_id, rc == -ERANGE ? synoring_AckStatus_ACK_ERR_RANGE :
                 (rc ? synoring_AckStatus_ACK_ERR_INVALID : synoring_AckStatus_ACK_OK),
                 rc ? "name: printable UTF-8, 1..26 bytes" : NULL);
        break;
    }
    case synoring_Command_get_device_time_tag: {
        synoring_Event ev = synoring_Event_init_zero;
        ev.which_event = synoring_Event_time_reply_tag;
        ev.event.time_reply.req_id = cmd.req_id;
        ev.event.time_reply.t_dev_us = received_us;
        ev.event.time_reply.boot_id = devclock_boot_id();
        ev.event.time_reply.t_dev_tx_us = devclock_us();
        uint8_t data[synoring_Event_size]; size_t n;
        if (proto_encode(synoring_Event_fields, &ev, data, sizeof(data), &n))
            ble_notify_event(data, n);
        send_ack(cmd.req_id, synoring_AckStatus_ACK_OK, NULL);
        break;
    }
    case synoring_Command_power_tag: {
        if ((int)cmd.cmd.power.action >= 100 && (int)cmd.cmd.power.action <= 102) {
            /* Bench diagnostic, not a PowerAction: PMID-from-BAT load test
             * with the charger attached (see brownout_trace.h). */
            static const uint32_t pt_ms[3] = { 2000, 10000, 30000 };
            int trc = brownout_pmid_test_request(pt_ms[(int)cmd.cmd.power.action - 100]);
            send_ack(cmd.req_id, trc ? synoring_AckStatus_ACK_ERR_BUSY : synoring_AckStatus_ACK_OK,
                     trc ? "pmid test busy" : NULL);
            break;
        }
        int rc = power_prepare(cmd.cmd.power.action);
        send_ack(cmd.req_id, rc == -ENOTSUP ? synoring_AckStatus_ACK_ERR_UNSUPPORTED :
            (rc ? synoring_AckStatus_ACK_ERR_BUSY : synoring_AckStatus_ACK_OK),
            rc == -ENOTSUP ? (cmd.cmd.power.action == synoring_PowerAction_POWER_SHIP ?
            "charger required" : "PMIC unavailable") : NULL);
        if (!rc) power_execute_later();
        break;
    }
    case synoring_Command_set_power_policy_tag: {
        int rc = power_set_policy(&cmd.cmd.set_power_policy);
        send_ack(cmd.req_id, rc ? synoring_AckStatus_ACK_ERR_RANGE : synoring_AckStatus_ACK_OK,
                 rc ? "invalid policy or settings write failed" : NULL);
        break;
    }
	case synoring_Command_get_device_status_tag:
		send_status_notify();
		send_ack(cmd.req_id, synoring_AckStatus_ACK_OK, NULL);
		break;
	default:
		printk("[cmd] unsupported tag %d\n", cmd.which_cmd);
		send_ack(cmd.req_id, synoring_AckStatus_ACK_ERR_UNSUPPORTED, NULL);
		break;
	}
}

/* ---- IMU stream thread ---- */
/*
 * Notifications are packed full. A FIFO batch rarely fits one ATT payload
 * exactly (RECORD: 12 samples, ~11 fit), and sending the rest alone cost a
 * whole packet for 1-3 samples: over a third of all packets on a weak link.
 * The samples that do not fill a packet are carried into the next FIFO batch
 * (at most one batch period later). Batches that fit whole (REALTIME) go out
 * unchanged.
 */
static synoring_ImuBatch part;
static uint8_t encoded[synoring_ImuBatch_size];
static synoring_ImuSample pend[2 * ARRAY_SIZE(part.samples)];
/* Orientation of each carried sample (6 bytes, see ImuBatch.orientation). */
static uint8_t pend_q[2 * ARRAY_SIZE(part.samples)][6];
static bool pend_orientation;
static unsigned pend_n;
static uint64_t pend_t0;
static double pend_period;
static uint32_t pend_odr;
static bool pend_boundary;

/* Loads the first n carried samples, and their orientation, into `part`. */
static void part_take(unsigned n)
{
    part.samples_count = n;
    memcpy(part.samples, pend, n * sizeof(part.samples[0]));
    part.orientation.size = pend_orientation ? n * sizeof(pend_q[0]) : 0;
    memcpy(part.orientation.bytes, pend_q, part.orientation.size);
}

/* Encodes and submits the longest prefix of pend that fits one packet.
 * Returns the number of samples sent, or 0 after counting a drop. */
static unsigned emit_prefix(uint32_t *seq)
{
    part = (synoring_ImuBatch)synoring_ImuBatch_init_zero;
    part.odr_hz = pend_odr;
    part.sample_period_us = pend_period;
    part.seq = (*seq)++;
    part.boot_id = devclock_boot_id();
    part.stream_boundary = pend_boundary;
    part.t_dev_us = pend_t0;
    part_take(MIN(pend_n, ARRAY_SIZE(part.samples)));
    size_t len = 0;
    while (part.samples_count &&
           (!proto_encode(synoring_ImuBatch_fields, &part, encoded, sizeof(encoded), &len) ||
            len > ble_max_payload())) part_take(part.samples_count - 1);
    unsigned n = part.samples_count;
    if (!n) {
        stream_drop();
        n = 1;  /* never stall on an unencodable sample */
    } else {
        stream_submit(encoded, len);
    }
    pend_n -= n;
    memmove(pend, pend + n, pend_n * sizeof(pend[0]));
    memmove(pend_q, pend_q + n, pend_n * sizeof(pend_q[0]));
    pend_t0 += (uint64_t)(n * pend_period + 0.5);
    pend_boundary = false;
    return n;
}

static void flush_pending(uint32_t *seq)
{
    while (pend_n) (void)emit_prefix(seq);
}

static void stream_thread(void *a, void *b, void *c)
{
    ARG_UNUSED(a); ARG_UNUSED(b); ARG_UNUSED(c);
    k_sem_take(&boot_ready, K_FOREVER);
    static synoring_ImuBatch batch;
    static struct motion_gate gate;
    static int32_t raw[ARRAY_SIZE(batch.samples)][6];
    uint32_t seq = 0, gate_dps = 0, gate_fs = 0;
    bool wait = true;
    for (;;) {
        if (wait) imu_wait();
        wait = false;
        k_mutex_lock(&stream_lock, K_FOREVER);
        if (!stream_running() || !ble_imu_subscribed()) {
            wait = true;
            pend_n = 0;  /* at most one batch period; the stream has ended */
            k_mutex_unlock(&stream_lock); continue;
        }
        int rc = imu_read_batch(&batch);
        if (rc) {
            wait = true;
            if (rc != -EAGAIN) stream_drop();
            k_mutex_unlock(&stream_lock); continue;
        }
        if (batch.stream_boundary) { seq = 0; pend_n = 0; }
        const unsigned fifo_count = batch.samples_count;
        bool summary = false;
        if (batch.stream_boundary || stream_gate_dps() != gate_dps || imu_get_gyro_fs() != gate_fs) {
            gate_dps = stream_gate_dps(); gate_fs = imu_get_gyro_fs();
            motion_gate_reset(&gate, gate_dps, gate_fs);
        }
        if (gate_dps) {
            for (unsigned i = 0; i < batch.samples_count; i++) {
                const synoring_ImuSample *s = &batch.samples[i];
                raw[i][0] = s->gx; raw[i][1] = s->gy; raw[i][2] = s->gz;
                raw[i][3] = s->ax; raw[i][4] = s->ay; raw[i][5] = s->az;
            }
            int32_t mean[6]; uint64_t mean_us;
            enum motion_gate_action action = motion_gate_batch(&gate, (const int32_t (*)[6])raw,
                batch.samples_count, batch.t_dev_us, batch.sample_period_us, mean, &mean_us);
            if (action == MOTION_GATE_HOLD) {
                flush_pending(&seq);  /* motion samples before the pause go out now */
                k_mutex_unlock(&stream_lock); continue;
            }
            if (action == MOTION_GATE_SUMMARY) {
                summary = true;
                // One averaged sample stands in for the withheld rest period.
                batch.samples_count = 1;
                // Qvar is not averaged: the newest reading stands for the window.
                const int32_t qvar = batch.samples[fifo_count - 1].qvar;
                batch.samples[0] = (synoring_ImuSample){.gx = mean[0], .gy = mean[1], .gz = mean[2],
                                                      .ax = mean[3], .ay = mean[4], .az = mean[5],
                                                      .qvar = qvar};
                batch.t_dev_us = mean_us;
                batch.stream_boundary = false;
                // The summary keeps the orientation of the newest sample.
                if (batch.orientation.size >= 6) {
                    memmove(batch.orientation.bytes,
                            batch.orientation.bytes + batch.orientation.size - 6, 6);
                    batch.orientation.size = 6;
                }
            }
        }
        // Carried samples join this batch only if they continue it seamlessly.
        if (pend_n) {
            const double next = pend_t0 + pend_n * pend_period;
            const double skew = next > batch.t_dev_us ? next - batch.t_dev_us : batch.t_dev_us - next;
            if (summary || pend_odr != batch.odr_hz || skew > pend_period / 2 ||
                pend_orientation != (batch.orientation.size != 0)) flush_pending(&seq);
        }
        if (!pend_n) {
            pend_t0 = batch.t_dev_us;
            pend_period = batch.sample_period_us;
            pend_odr = batch.odr_hz;
            pend_boundary = batch.stream_boundary;
            pend_orientation = batch.orientation.size != 0;
        }
        memcpy(pend + pend_n, batch.samples, batch.samples_count * sizeof(batch.samples[0]));
        memcpy(pend_q + pend_n, batch.orientation.bytes, batch.orientation.size);
        pend_n += batch.samples_count;
        // Send full packets; keep a final partial packet for the next batch
        // unless it already holds a whole FIFO batch (REALTIME) or is a summary.
        while (pend_n) {
            const unsigned before = pend_n;
            if (summary || pend_n >= fifo_count || pend_n > ARRAY_SIZE(part.samples)) {
                (void)emit_prefix(&seq);
                continue;
            }
            // Would the remainder fill a packet? Only a prefix shorter than
            // pend_n proves the packet is full.
            const uint64_t t0 = pend_t0; const uint32_t s0 = seq; const bool b0 = pend_boundary;
            part = (synoring_ImuBatch)synoring_ImuBatch_init_zero;
            part.odr_hz = pend_odr; part.sample_period_us = pend_period; part.seq = s0;
            part.boot_id = devclock_boot_id(); part.stream_boundary = b0; part.t_dev_us = t0;
            part_take(pend_n);
            size_t len = 0;
            const bool fits = proto_encode(synoring_ImuBatch_fields, &part, encoded, sizeof(encoded), &len) &&
                              len <= ble_max_payload();
            if (fits) break;  /* partial packet: carry it */
            (void)emit_prefix(&seq);
            if (pend_n == before) break;
        }
        k_mutex_unlock(&stream_lock);
    }
}
K_THREAD_DEFINE(stream_tid, 3072, stream_thread, NULL, NULL, NULL, 5, 0, 0);

/* ---- Touch sampling thread ---- */
static void touch_thread(void *a, void *b, void *c)
{
	ARG_UNUSED(a); ARG_UNUSED(b); ARG_UNUSED(c);
	k_sem_take(&boot_ready, K_FOREVER);
	bool near = false;
	for (;;) {
		k_sem_take(&hi_sem, touch_idle_wait(near));
		if (power_suspending()) continue;

		bool active = false;
		int32_t pos = -1;
		int16_t s[6];
		bool was_active = false;

		do {
			uint64_t t_touch = devclock_us();
			int touch_rc = touch_read(&active, &pos, s);
			touch_debug_sample();
			if (touch_rc != 0) {
				/* Tracker tolerates a short bus interruption, then releases.
				 * Never publish invented raw readings for a retained contact. */
				for (int i = 0; i < 6; i++) {
					s[i] = 0;
				}
			}
			if (touch_rc == 0) {
				int16_t peak = 0;
				for (int i = 0; i < 6; i++) peak = MAX(peak, s[i]);
				near = (uint32_t)MAX(peak, 0) * 2 >= touch_hw_threshold();
			} else {
				near = false;
			}
			/* Idle frames only when raw readings are wanted; contacts and the
			 * release frame always. */
			if ((touch_rc == 0 && (active || touch_raw_idle())) || (was_active && !active)) {
				synoring_TouchFrame f = synoring_TouchFrame_init_zero;
				f.boot_id = devclock_boot_id();
				f.t_dev_us = t_touch;
				f.active = active;
				f.position = pos;
				f.sensors_count = 6;
				for (int i = 0; i < 6; i++) {
					f.sensors[i] = s[i];
				}
				uint8_t buf[synoring_TouchFrame_size]; size_t len = 0;
				if (ble_touch_subscribed() &&
				    proto_encode(synoring_TouchFrame_fields, &f, buf, sizeof(buf), &len)) {
					/* Never blocks: a slow link gets the newest frame, not
					 * a backlog, and the release frame in any case. */
					touch_tx_submit(buf, (uint16_t)len, was_active && !active);
				}
			}
			if (active) power_activity();
			was_active = active;
			if (active) {
				k_msleep(stream_touch_ms());
			}
		} while (active && !power_suspending());
	}
}
K_THREAD_DEFINE(touch_tid, 2048, touch_thread, NULL, NULL, NULL, 6, 0, 0);

/* Print the early RAM capture; never consume or clear hardware evidence here. */
static void print_reset_reason(void)
{
	synoring_BootDiagnostics boot;
	power_diagnostics_boot_get(&boot);
	uint32_t rr = boot.resetreas_raw;
	power_boot_reason(rr);

	/* The raw word is the SoC's own RESETREAS (RESET peripheral on the
	 * nRF54L); the nrfx masks below name its bits. */
	static const struct { uint32_t mask; const char *name; } reasons[] = {
		{NRFX_RESET_REASON_RESETPIN_MASK, " RESETPIN"},
		{NRFX_RESET_REASON_DOG_MASK, " WATCHDOG"},
		{NRFX_RESET_REASON_SREQ_MASK, " SOFT-RESET"},
		{NRFX_RESET_REASON_LOCKUP_MASK, " CPU-LOCKUP"},
		{NRFX_RESET_REASON_OFF_MASK, " GPIO-WAKE"},
		{NRFX_RESET_REASON_DIF_MASK, " DEBUG-IF"},
#if NRFX_RESET_REASON_HAS_VBUS
		{NRFX_RESET_REASON_VBUS_MASK, " VBUS-WAKE"},
#endif
#if NRFX_RESET_REASON_HAS_CTRLAPSOFT
		{NRFX_RESET_REASON_CTRLAPSOFT_MASK | NRFX_RESET_REASON_CTRLAPHARD_MASK |
		 NRFX_RESET_REASON_CTRLAPPIN_MASK, " DEBUGGER-RESET"},
#endif
	};
	printk("RESETREAS=0x%08x", rr);
	ARRAY_FOR_EACH(reasons, i) {
		if (rr & reasons[i].mask) printk("%s", reasons[i].name);
	}
	printk("\n");
	if (rr == 0) {
		printk("  -> 0: power-on/brownout not distinguished; no proved cause\n");
	}
}

int main(void)
{
	printk("\n=== synoring (board " CONFIG_SYNORING_HW_REV ") ===\n");
	print_reset_reason();
	recovery_boot();
	bool init_ok = true;	/* confirm OTA only after the whole init chain */

	/* FIRST: raise the system rail from the PMIC's 1.8V default to 3.0V.
	 * Everything else runs on this rail and has almost no margin at 1.8V, so
	 * this must happen before the radio/IMU draw current. */
	if (pmic_init() != 0) {
		printk("PMIC init failed — rail may still be 1.8V\n");
		/* Reset and try again; returns once the retries are used up. */
		recovery_reset(RECOVERY_PMIC_INIT);
		init_ok = false;
	}

	/* Bring-up log only (PMIC ADC; -ENOTSUP on parts without one). Costs 40 ms
	 * of boot time on battery, 300 ms on the charger. */
	uint16_t vbat_mv;
	if (pmic_read_vbat_mv(&vbat_mv) == 0) {
		printk("[pmic] VBAT %u mV\n", vbat_mv);
	}

	(void)battery_monitor_init();
	devclock_init();
	battery_monitor_tick();
	proto_selftest();

	/* Bring-up: IMU/touch failures are non-fatal so the RTT console stays up
	 * for observation even if one bus isn't wired yet. */
	bool imu_ok = imu_init() == 0;
	if (!imu_ok) {
		printk("IMU init failed\n");
		init_ok = false;
	} else {
		printk("IMU init OK, streaming...\n");
	}

	bool touch_ok = touch_init() == 0;
	if (!touch_ok) {
		printk("touch init failed\n");
		init_ok = false;
	} else {
		printk("touch init OK\n");
	}
	hi_init();
	devinfo_sensors(imu_ok, touch_ok, touch_device_id());
	if (imu_ok && stream_profile_init()) init_ok = false;
	ble_set_command_handler(on_command);
	ble_set_status_filler(status_filler);

	if (ble_service_init() != 0) {
		printk("BLE init failed\n");
		recovery_reset(RECOVERY_BLE_INIT);
		init_ok = false;	/* BLE is the OTA recovery channel: no BLE, no confirm */
	}

	ble_set_command_handler(on_command);
	ble_set_status_filler(status_filler);

	power_init();
	k_sem_give(&boot_ready);
	k_sem_give(&boot_ready);
	/* OTA safety net: this image boots in "test" state after a swap and is
	 * confirmed only if PMIC, IMU, touch and BLE initialization succeeded.
	 * Failures clear init_ok while allowing recovery over BLE. An unconfirmed
	 * image rolls back to the previous slot on the next reset. */
	if (init_ok && !boot_is_img_confirmed()) {
		int rc = boot_write_img_confirmed();
		printk("[ota] image confirmed (rc=%d)\n", rc);
	} else if (!init_ok) {
		printk("[ota] init incomplete - NOT confirming (rollback stays armed)\n");
	}

	/* All work runs in the stream/touch threads; main only sleeps. */
	bool boot_log_sent = false;
	/* A boot that came up incomplete keeps its reset counts, so the next one
	 * does not spend another round of retries on the same fault. */
	bool settled = !init_ok;
	while (1) {
		k_msleep(1000);
		if (!settled && k_uptime_get() >= RECOVERY_SETTLE_MS) {
			recovery_healthy();
			settled = true;
		}
		if (!ble_connected()) {
			boot_log_sent = false;
		} else if (!boot_log_sent) {
			/* Once per connection: PMIC state seen before pmic_init wrote it,
			 * plus this boot's reset cause. Defaults here (b0/82/3c) mean the
			 * PMIC restarted (Ship Mode exit), not only the MCU. rec= is how
			 * many init-failure/radio-assert resets in a row led to this boot. */
			synoring_BootDiagnostics bd; power_diagnostics_boot_get(&bd);
			uint8_t br[3]; pmic_boot_regs_get(br);
			struct recovery_record rec; recovery_boot_get(&rec);
			boot_log_sent = devlog("boot pre LDO=%02x CC0=%02x VBAT=%02x RR=%08x up=%us rec=%u/%u",
					       br[0], br[1], br[2], bd.resetreas_raw,
					       (unsigned)(k_uptime_get() / 1000),
					       rec.init_resets, rec.assert_resets) == 0;
		}
		if (!power_suspending()) {
			pmic_diagnostics_poll();
			battery_monitor_tick();
			synoring_SupplyMonitor supply;
			battery_monitor_fill(&supply);
			power_diagnostics_checkpoint_tick(&supply);
		}
		if (ble_connected()) send_status_notify();
		power_tick();
	}
	return 0;
}
