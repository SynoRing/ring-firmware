#include "stream_profile.h"
#include "pmic.h"
#include "imu.h"
#include "ble_service.h"
#include "proto_io.h"
#include "tx_ring.h"
#include <errno.h>
#include <zephyr/sys/printk.h>
#include <zephyr/mgmt/mcumgr/mgmt/callbacks.h>
#include <zephyr/mgmt/mcumgr/grp/img_mgmt/img_mgmt_callbacks.h>

K_MUTEX_DEFINE(stream_lock);
/* IDLE: 30-45 ms with peripheral latency 30. The ring still sleeps up to
 * 1.4 s between events when it has nothing to send, but whatever it does have
 * (touch frames) leaves at the next 45 ms event with no link change. A long
 * interval instead made every start wait for a connection update, which the
 * central schedules by how seldom the ring listens: 11-13 s from 400 ms /
 * latency 4, against 4-7 s from here (Windows, measured 2026-12-29).
 * touch_ms: one frame per connection event. */
#define IDLE_SETTINGS {0, 2, 24, 36, 30, 0, 40, 1, false}
/* Strip polling while a finger rests on it and no client listens. */
#define TOUCH_UNWATCHED_MS 200
/* After connecting, the client gets this long for discovery and its first
 * commands on the link the central chose before the ring asks for its own. */
#define CONNECT_LINK_DELAY_MS 5000
static struct stream_settings cfg = IDLE_SETTINGS;
static const struct stream_settings presets[] = {
    IDLE_SETTINGS,
    {1, 2, 6, 12, 0, 0, 10, 2, false},
    /* RECORD: 30-50 ms while the link keeps up; stream_submit() boosts to
     * 7.5-15 ms while a backlog builds (see record_link_adapt). */
    {2, 12, 24, 40, 0, 3000, 20, 2, true},
    {3, 2, 6, 12, 0, 0, 200, 2, false},
};
/* A stream started without an explicit profile (CCC-driven) uses REALTIME on
 * VIN and RECORD on battery. Clients may still request REALTIME on battery. */
static synoring_StreamProfile default_profile(void)
{
    return pmic_vin_present() ? 1 : 2;
}
static bool wanted, ready, profile_pending, subscribed;
/* RECORD link adaptation: fast interval while frames back up. */
#define RECORD_BOOST_FRAMES   6        /* ~0.3 s of packed 12-sample batches */
#define RECORD_BOOST_CI_MIN   6        /* 7.5 ms */
#define RECORD_BOOST_CI_MAX   12       /* 15 ms */
#define RECORD_RELAX_MS       10000    /* drained this long: back to presets */
static bool record_boosted;
static int64_t record_backlog_ms;
static uint32_t pending_id, drops;
static struct tx_ring queue;
/* Binary doorbell, not a frame count: the consumer drains the queue before
 * waiting. A producer racing the empty check leaves a token for that wait. */
static K_SEM_DEFINE(tx_ready, 0, 1);
static unsigned link_attempts;
static void retry_link(struct k_work *work)
{
    ARG_UNUSED(work);
    k_mutex_lock(&stream_lock, K_FOREVER);
    uint32_t interval, latency, phy;
    ble_link(&interval, &latency, &phy);
    bool mismatch = interval < cfg.ci_min * 1250U || interval > cfg.ci_max * 1250U ||
                    latency != cfg.latency || phy != cfg.phy;
    if (ble_connected() && mismatch && link_attempts++ < 60) {
        (void)ble_request_link(cfg.ci_min, cfg.ci_max, cfg.latency, cfg.phy);
        k_work_reschedule(k_work_delayable_from_work(work), K_MSEC(500));
    }
    k_mutex_unlock(&stream_lock);
}
K_WORK_DELAYABLE_DEFINE(link_work, retry_link);

static void applied(struct k_work *work)
{
    ARG_UNUSED(work);
    k_mutex_lock(&stream_lock, K_FOREVER);
    if (profile_pending && ble_connected()) {
        synoring_Event ev = synoring_Event_init_zero;
        ev.which_event = synoring_Event_profile_applied_tag;
        synoring_ProfileApplied *p = &ev.event.profile_applied;
        p->profile = cfg.profile; p->req_id = pending_id;
        uint32_t us;
        ble_link(&us, &p->latency_actual, &p->phy_actual);
        p->ci_actual = us / 1250;
        uint8_t data[synoring_Event_size]; size_t len;
        if (proto_encode(synoring_Event_fields, &ev, data, sizeof(data), &len))
            ble_notify_event(data, len);
        profile_pending = false;
    }
    k_mutex_unlock(&stream_lock);
}
K_WORK_DELAYABLE_DEFINE(applied_work, applied);

static bool runs(void)
{
    return ready && wanted && subscribed && cfg.profile != synoring_StreamProfile_PROFILE_IDLE &&
           cfg.profile != synoring_StreamProfile_PROFILE_TRANSFER;
}
bool stream_running(void) { return runs(); }

int stream_profile_apply(synoring_StreamProfile p, const synoring_CustomProfile *c, uint32_t req_id)
{
    struct stream_settings next;
    if ((unsigned)p < ARRAY_SIZE(presets)) next = presets[p];
    else if (p == synoring_StreamProfile_PROFILE_CUSTOM && c) {
        if (c->batch_size < 1 || c->batch_size > 12 || c->ci_min < 6 ||
            c->ci_max < c->ci_min || c->ci_max > 3200 || c->latency > 499 ||
            (uint64_t)c->ci_max * (c->latency + 1) * 2500 >= 6000000 ||
            (c->phy != 1 && c->phy != 2) || c->on_tx_full > 1 || c->buffer_ms > 1000 ||
            c->motion_gate_dps > 100)
            return -EINVAL;
        next = (struct stream_settings){p, c->batch_size, c->ci_min, c->ci_max,
            c->latency, c->buffer_ms, 10, c->phy, c->on_tx_full == 1, c->motion_gate_dps};
    } else return -EINVAL;
    k_mutex_lock(&stream_lock, K_FOREVER);
    // A CCC-driven automatic transition must not replace a command's pending
    // ProfileApplied request ID. Its subscription worker retries after reply.
    if (profile_pending && pending_id) { k_mutex_unlock(&stream_lock); return -EBUSY; }
    bool enable = ready && wanted && subscribed && p != 0 && p != 3;
    int rc = ready ? imu_fifo_configure(enable, next.batch) : 0;
    if (!rc) {
        cfg = next; tx_ring_clear(&queue); record_boosted = false;
        if (p == 0) wanted = false;
        // Link refusal is reported through actual values, not a false command failure.
        // Exiting one stream and entering another briefly visits IDLE. A
        // slow IDLE link update can otherwise complete *after* the new mode
        // was selected and stall commands/data for seconds on Windows.
        // Stop sampling immediately, but debounce the low-power link request.
        if (p != synoring_StreamProfile_PROFILE_IDLE)
            (void)ble_request_link(next.ci_min, next.ci_max, next.latency, next.phy);
        link_attempts = 0;
        k_work_reschedule(&link_work, K_MSEC(p == synoring_StreamProfile_PROFILE_IDLE ? 2000 : 500));
        pending_id = req_id; profile_pending = true;
        k_work_reschedule(&applied_work, K_MSEC(100));
    }
    k_mutex_unlock(&stream_lock);
    return rc;
}

int stream_configure(uint32_t odr, uint32_t afs, uint32_t gfs, uint32_t batch, bool orientation)
{
    if (batch < 1 || batch > 12 || !imu_config_valid(odr, afs, gfs) ||
        !imu_orientation_valid(odr, batch, orientation)) return -EINVAL;
    k_mutex_lock(&stream_lock, K_FOREVER);
    int rc = imu_fifo_configure(false, cfg.batch);
    if (!rc) rc = imu_set_config(odr, afs, gfs);
    if (!rc) {
        imu_set_orientation(orientation);
        cfg.batch = batch; rc = imu_fifo_configure(runs(), batch);
    }
    tx_ring_clear(&queue);
    k_mutex_unlock(&stream_lock);
    return rc;
}

int stream_start(bool enabled)
{
    k_mutex_lock(&stream_lock, K_FOREVER);
    if (enabled && (!ready || cfg.profile == 3)) {
        k_mutex_unlock(&stream_lock); return -EBUSY;
    }
    wanted = enabled;
    if (enabled && cfg.profile == 0) cfg = presets[default_profile()];
    int rc = imu_fifo_configure(runs(), cfg.batch);
    if (!enabled) tx_ring_clear(&queue);
    k_mutex_unlock(&stream_lock);
    return rc;
}

static void subscription_work_fn(struct k_work *w)
{
    int rc = 0;
    k_mutex_lock(&stream_lock, K_FOREVER);
    if (!subscribed) rc = stream_profile_apply(0, NULL, 0);
    // Touch frames travel on the IDLE link as they are; only an IMU stream
    // needs a faster one. A touch client that wants more asks for a profile.
    else if (cfg.profile == 0 && ble_imu_subscribed())
        rc = stream_profile_apply(default_profile(), NULL, 0);
    k_mutex_unlock(&stream_lock);
    if (rc == -EBUSY)
        k_work_reschedule(k_work_delayable_from_work(w), K_MSEC(100));
}
K_WORK_DELAYABLE_DEFINE(subscription_work, subscription_work_fn);
void stream_profile_subscriptions(bool any)
{ subscribed = any; k_work_reschedule(&subscription_work, K_NO_WAIT); }
void stream_profile_connected(void)
{
    // The central picks the first link (Windows: 15 ms, no latency) and nothing
    // asked for another one until the first profile change, so an untouched
    // connection stayed on the most expensive link.
    k_mutex_lock(&stream_lock, K_FOREVER);
    link_attempts = 0;
    k_work_reschedule(&link_work, K_MSEC(CONNECT_LINK_DELAY_MS));
    k_mutex_unlock(&stream_lock);
}
void stream_profile_disconnected(void)
{
    wanted = false; subscribed = false; profile_pending = false;
    k_work_reschedule(&subscription_work, K_NO_WAIT);
}
void stream_profile_link_updated(void)
{
    // Keep the 100 ms deadline to allow both PHY and interval callbacks to settle.
}
uint32_t stream_touch_ms(void)
{
    if (cfg.profile == synoring_StreamProfile_PROFILE_IDLE && !ble_touch_subscribed())
        return TOUCH_UNWATCHED_MS;
    return cfg.touch_ms;
}
uint32_t stream_gate_dps(void) { return cfg.gate_dps; }
void stream_profile_status(synoring_DeviceStatus *s)
{
    k_mutex_lock(&stream_lock, K_FOREVER);
    s->profile = cfg.profile; s->batch_size = cfg.batch; s->streaming = runs();
    s->orientation = imu_get_orientation();
    s->drops = drops;
    ble_link(&s->conn_interval_us, &s->conn_latency, &s->phy);
    k_mutex_unlock(&stream_lock);
}
void stream_drop(void) { drops++; }

/* Called with stream_lock held. Changes only the current link target; the
 * link_work retry loop then holds the connection to it. */
static void record_link_adapt(void)
{
    if (cfg.profile != synoring_StreamProfile_PROFILE_RECORD) return;
    const int64_t now = k_uptime_get();
    if (queue.count > 1) record_backlog_ms = now;
    bool change = false;
    if (!record_boosted && queue.count >= RECORD_BOOST_FRAMES) {
        record_boosted = true;
        cfg.ci_min = RECORD_BOOST_CI_MIN; cfg.ci_max = RECORD_BOOST_CI_MAX;
        change = true;
    } else if (record_boosted && now - record_backlog_ms >= RECORD_RELAX_MS) {
        const struct stream_settings *preset = &presets[synoring_StreamProfile_PROFILE_RECORD];
        record_boosted = false;
        cfg.ci_min = preset->ci_min; cfg.ci_max = preset->ci_max;
        change = true;
    }
    if (change) {
        printk("[stream] RECORD link %s (queue %u)\n", record_boosted ? "boost" : "relax",
               (unsigned)queue.count);
        (void)ble_request_link(cfg.ci_min, cfg.ci_max, cfg.latency, cfg.phy);
        link_attempts = 0;
        k_work_reschedule(&link_work, K_MSEC(500));
    }
}

void stream_submit(const uint8_t *data, size_t len)
{
    // Called with stream_lock held. Sampling never sleeps for TX backpressure.
    if (len > TX_FRAME_SIZE) { drops++; return; }
    size_t limit = !cfg.retry ? 8 : cfg.buffer_ms ?
        MIN(TX_RING_COUNT, 2 + (imu_get_odr() * cfg.buffer_ms / 1000) * 2 / cfg.batch) : 2;
    if (tx_ring_push(&queue, data, len, limit)) drops++;
    record_link_adapt();
    k_sem_give(&tx_ready);
}

static void tx_thread(void *a, void *b, void *c)
{
    ARG_UNUSED(a); ARG_UNUSED(b); ARG_UNUSED(c);
    for (;;) {
        k_mutex_lock(&stream_lock, K_FOREVER);
        struct tx_frame *f = tx_ring_front(&queue);
        struct tx_frame frame;
        bool have = f != NULL, retry = cfg.retry;
        if (have) { frame = *f; tx_ring_pop(&queue); }
        uint32_t ci, latency, phy; ble_link(&ci, &latency, &phy);
        k_mutex_unlock(&stream_lock);
        if (!have) {
            k_sem_take(&tx_ready, K_FOREVER);
            continue;
        }
        // bt_gatt_notify may block waiting for a controller buffer. Never
        // hold stream_lock or run it on the FIFO acquisition thread.
        int rc = have ? ble_notify_imu(frame.data, frame.len) : 0;
        if (have && retry && (rc == -ENOMEM || rc == -EAGAIN)) {
            // Retain the oldest frame locally while acquisition fills the ring.
            // A fade can stall the link for seconds; giving up after a few
            // intervals dropped frames while the ring still had room.
            while (rc && ble_connected() && stream_running()) {
                k_usleep(MAX(ci, 7500));
                rc = ble_notify_imu(frame.data, frame.len);
            }
        }
        if (have && rc) { k_mutex_lock(&stream_lock, K_FOREVER); drops++; k_mutex_unlock(&stream_lock); }
        // Only back off on a failed send. Empty queues sleep until a producer
        // signals; successful sends immediately drain any queued frames.
        if (rc) k_usleep(MAX(ci, 7500));
    }
}
K_THREAD_DEFINE(tx_tid, 1536, tx_thread, NULL, NULL, NULL, 7, 0, 0);

static struct stream_settings before_ota;
static bool transfer_active, before_wanted;
static enum mgmt_cb_return dfu_event(uint32_t event, enum mgmt_cb_return prev,
    int32_t *rc, uint16_t *group, bool *abort_more, void *data, size_t size)
{
    ARG_UNUSED(rc); ARG_UNUSED(group); ARG_UNUSED(abort_more); ARG_UNUSED(data); ARG_UNUSED(size);
    if (event == MGMT_EVT_OP_IMG_MGMT_DFU_STARTED && !transfer_active) {
        before_ota = cfg; before_wanted = wanted; transfer_active = true;
        stream_profile_apply(3, NULL, 0);
    } else if (transfer_active && (event == MGMT_EVT_OP_IMG_MGMT_DFU_STOPPED ||
                                  event == MGMT_EVT_OP_IMG_MGMT_DFU_PENDING)) {
        transfer_active = false;
        synoring_CustomProfile custom = {before_ota.batch, before_ota.ci_min, before_ota.ci_max,
            before_ota.latency, before_ota.phy, before_ota.retry, before_ota.buffer_ms,
            before_ota.gate_dps};
        wanted = before_wanted;
        stream_profile_apply(before_ota.profile, &custom, 0);
    }
    return prev;
}
static struct mgmt_callback dfu_cb = {.callback = dfu_event, .event_id =
    MGMT_EVT_OP_IMG_MGMT_DFU_STARTED | MGMT_EVT_OP_IMG_MGMT_DFU_STOPPED |
    MGMT_EVT_OP_IMG_MGMT_DFU_PENDING};
int stream_profile_init(void)
{
    ready = true; mgmt_callback_register(&dfu_cb);
    return imu_fifo_configure(false, cfg.batch);
}
