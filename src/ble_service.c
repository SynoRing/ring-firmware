#include "ble_service.h"
#include "devinfo.h"
#include "devclock.h"
#include "stream_profile.h"
#include "synoring.pb.h"
#include "status_transport.h"
#include "touch_tx.h"
#include <errno.h>
#include <string.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/printk.h>
#include <zephyr/settings/settings.h>
#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/conn.h>
#include <zephyr/bluetooth/gatt.h>
#include <zephyr/bluetooth/uuid.h>

/* ---- SynoRing GATT service UUIDs (base f3a1xxxx-5b2e-4c7d-9a6f-1e8c2d4b7a90) ---- */
#define UUID_SVC   BT_UUID_128_ENCODE(0xf3a10000,0x5b2e,0x4c7d,0x9a6f,0x1e8c2d4b7a90)
#define UUID_IMU   BT_UUID_128_ENCODE(0xf3a10001,0x5b2e,0x4c7d,0x9a6f,0x1e8c2d4b7a90)
#define UUID_STAT  BT_UUID_128_ENCODE(0xf3a10002,0x5b2e,0x4c7d,0x9a6f,0x1e8c2d4b7a90)
#define UUID_CTRL  BT_UUID_128_ENCODE(0xf3a10003,0x5b2e,0x4c7d,0x9a6f,0x1e8c2d4b7a90)
#define UUID_EVT   BT_UUID_128_ENCODE(0xf3a10004,0x5b2e,0x4c7d,0x9a6f,0x1e8c2d4b7a90)
#define UUID_INFO BT_UUID_128_ENCODE(0xf3a10006,0x5b2e,0x4c7d,0x9a6f,0x1e8c2d4b7a90)
#define UUID_TOUCH BT_UUID_128_ENCODE(0xf3a10005,0x5b2e,0x4c7d,0x9a6f,0x1e8c2d4b7a90)

static struct bt_uuid_128 uuid_svc  = BT_UUID_INIT_128(UUID_SVC);
static struct bt_uuid_128 uuid_imu  = BT_UUID_INIT_128(UUID_IMU);
static struct bt_uuid_128 uuid_stat = BT_UUID_INIT_128(UUID_STAT);
static struct bt_uuid_128 uuid_ctrl = BT_UUID_INIT_128(UUID_CTRL);
static struct bt_uuid_128 uuid_evt   = BT_UUID_INIT_128(UUID_EVT);
static struct bt_uuid_128 uuid_touch = BT_UUID_INIT_128(UUID_TOUCH);

static struct bt_uuid_128 uuid_info = BT_UUID_INIT_128(UUID_INFO);
static struct bt_conn *cur_conn;
static struct k_spinlock conn_lock;
static struct bt_conn *conn_acquire(void)
{
    k_spinlock_key_t key = k_spin_lock(&conn_lock);
    struct bt_conn *conn = cur_conn ? bt_conn_ref(cur_conn) : NULL;
    k_spin_unlock(&conn_lock, key);
    return conn;
}
static volatile bool imu_ccc_on, evt_ccc_on, stat_ccc_on, touch_ccc_on;
static ble_command_cb_t cmd_cb;

/* App-injected filler: serializes DeviceStatus into buf, returns encoded length */
static ble_status_fill_t status_fill;
static struct status_blob status_reads[CONFIG_BT_MAX_CONN];
K_MUTEX_DEFINE(status_read_lock);

static void status_read_invalidate(struct bt_conn *conn)
{
    unsigned index = bt_conn_index(conn);
    if (index >= ARRAY_SIZE(status_reads)) return;
    k_mutex_lock(&status_read_lock, K_FOREVER);
    status_reads[index].valid = false;
    k_mutex_unlock(&status_read_lock);
}

void ble_set_status_filler(ble_status_fill_t f)
{
	status_fill = f;
}

static ssize_t info_read(struct bt_conn *conn, const struct bt_gatt_attr *attr,
                         void *buf, uint16_t len, uint16_t offset)
{
    ARG_UNUSED(conn); ARG_UNUSED(attr);
    return devinfo_read(buf, len, offset);
}

static ssize_t stat_read(struct bt_conn *conn, const struct bt_gatt_attr *attr,
			 void *buf, uint16_t len, uint16_t offset)
{
    ARG_UNUSED(attr);
    unsigned index = bt_conn_index(conn);
    if (index >= ARRAY_SIZE(status_reads)) return BT_GATT_ERR(BT_ATT_ERR_UNLIKELY);
    k_mutex_lock(&status_read_lock, K_FOREVER);
    int rc = status_blob_read(&status_reads[index], status_fill, buf, len, offset, k_uptime_get());
    k_mutex_unlock(&status_read_lock);
    if (rc == -EINVAL || rc == -ESTALE) return BT_GATT_ERR(BT_ATT_ERR_INVALID_OFFSET);
    return rc < 0 ? BT_GATT_ERR(BT_ATT_ERR_UNLIKELY) : rc;
}

static void imu_ccc_cfg(const struct bt_gatt_attr *a, uint16_t v)
{
	ARG_UNUSED(a);
	imu_ccc_on = (v == BT_GATT_CCC_NOTIFY);
	stream_profile_subscriptions(imu_ccc_on || touch_ccc_on);
}
static void evt_ccc_cfg(const struct bt_gatt_attr *a, uint16_t v)
{
	ARG_UNUSED(a);
	evt_ccc_on = (v == BT_GATT_CCC_NOTIFY);
}
static void stat_ccc_cfg(const struct bt_gatt_attr *a, uint16_t v)
{
	ARG_UNUSED(a);
	stat_ccc_on = (v == BT_GATT_CCC_NOTIFY);
}
static void touch_ccc_cfg(const struct bt_gatt_attr *a, uint16_t v)
{
	ARG_UNUSED(a);
	touch_ccc_on = (v == BT_GATT_CCC_NOTIFY);
	stream_profile_subscriptions(imu_ccc_on || touch_ccc_on);
}

static ssize_t ctrl_write(struct bt_conn *conn, const struct bt_gatt_attr *attr,
			  const void *buf, uint16_t len, uint16_t offset, uint8_t flags)
{
	uint64_t received_us = devclock_us();
	ARG_UNUSED(conn);
	ARG_UNUSED(attr);
	ARG_UNUSED(flags);
	if (offset != 0) {
		return BT_GATT_ERR(BT_ATT_ERR_INVALID_OFFSET);
	}
	if (cmd_cb) {
		cmd_cb((const uint8_t *)buf, len, received_us);
	}
	return len;
}

/* attrs indices (used for notify):
 * [0]  PRIMARY_SERVICE
 * [1]  IMU-chrc   [2]  IMU-val   [3]  IMU-ccc
 * [4]  STAT-chrc  [5]  STAT-val  [6]  STAT-ccc
 * [7]  CTRL-chrc  [8]  CTRL-val
 * [9]  EVT-chrc   [10] EVT-val   [11] EVT-ccc
 * [12] TOUCH-chrc [13] TOUCH-val [14] TOUCH-ccc
 */
BT_GATT_SERVICE_DEFINE(synoring_svc,
	BT_GATT_PRIMARY_SERVICE(&uuid_svc),
	BT_GATT_CHARACTERISTIC(&uuid_imu.uuid, BT_GATT_CHRC_NOTIFY,
		BT_GATT_PERM_NONE, NULL, NULL, NULL),
	BT_GATT_CCC(imu_ccc_cfg, BT_GATT_PERM_READ | BT_GATT_PERM_WRITE),
	BT_GATT_CHARACTERISTIC(&uuid_stat.uuid, BT_GATT_CHRC_READ | BT_GATT_CHRC_NOTIFY,
		BT_GATT_PERM_READ, stat_read, NULL, NULL),
	BT_GATT_CCC(stat_ccc_cfg, BT_GATT_PERM_READ | BT_GATT_PERM_WRITE),
	BT_GATT_CHARACTERISTIC(&uuid_ctrl.uuid, BT_GATT_CHRC_WRITE,
		BT_GATT_PERM_WRITE, NULL, ctrl_write, NULL),
	BT_GATT_CHARACTERISTIC(&uuid_evt.uuid, BT_GATT_CHRC_NOTIFY,
		BT_GATT_PERM_NONE, NULL, NULL, NULL),
	BT_GATT_CCC(evt_ccc_cfg, BT_GATT_PERM_READ | BT_GATT_PERM_WRITE),
	BT_GATT_CHARACTERISTIC(&uuid_touch.uuid, BT_GATT_CHRC_NOTIFY,
		BT_GATT_PERM_NONE, NULL, NULL, NULL),
	BT_GATT_CCC(touch_ccc_cfg, BT_GATT_PERM_READ | BT_GATT_PERM_WRITE),
	BT_GATT_CHARACTERISTIC(&uuid_info.uuid, BT_GATT_CHRC_READ,
		BT_GATT_PERM_READ, info_read, NULL, NULL),
);

static int start_adv(void)
{
    const char *name = bt_get_name();
    /* Hosts find a ring by service UUID, never by name: flags (3 bytes) plus
     * the 128-bit UUID (18 bytes) fit the 31-byte advertising packet, so a
     * passive scan is enough. The name (up to 26 bytes) is display only and
     * goes in the scan response. */
    const struct bt_data ad[] = {
        BT_DATA_BYTES(BT_DATA_FLAGS, BT_LE_AD_GENERAL | BT_LE_AD_NO_BREDR),
        BT_DATA_BYTES(BT_DATA_UUID128_ALL, UUID_SVC),
    };
	/* FAST_2 (100-150ms): reasonable connect latency without FAST_1's
	 * radio-burst density (the supply rail is still marginal). */
    const struct bt_data sd[] = { BT_DATA(BT_DATA_NAME_COMPLETE, name, strlen(name)) };
	int err = bt_le_adv_start(BT_LE_ADV_CONN_FAST_2, ad, ARRAY_SIZE(ad), sd, ARRAY_SIZE(sd));

	if (err) {
		printk("[ble] adv start %d\n", err);
	} else {
		printk("[ble] advertising as %s\n", name);
	}
	return err;
}

/* With MAX_CONN=1, disconnected() can run before the stack releases its last
 * reference. Even a work item submitted there can run too early. Submit only
 * from recycled(), which tells us that a connection slot is actually free. */
static void adv_work_handler(struct k_work *w)
{
	ARG_UNUSED(w);
	if (!cur_conn) {
		start_adv();
	}
}
static K_WORK_DEFINE(adv_work, adv_work_handler);

static struct bt_gatt_exchange_params mtu_params;
static void mtu_done(struct bt_conn *c, uint8_t err,
		     struct bt_gatt_exchange_params *p)
{
	ARG_UNUSED(p);
	printk("[ble] MTU exchange %s, mtu=%u\n",
	       err ? "err" : "ok", bt_gatt_get_mtu(c));
}

static void connected(struct bt_conn *conn, uint8_t err)
{
	if (err) {
		printk("[ble] connect err %u\n", err);
		return;
	}
    status_read_invalidate(conn);
    k_spinlock_key_t key = k_spin_lock(&conn_lock);
	cur_conn = bt_conn_ref(conn);
    k_spin_unlock(&conn_lock, key);
	printk("[ble] connected\n");
	mtu_params.func = mtu_done;
	int mtu_err = bt_gatt_exchange_mtu(conn, &mtu_params);

	if (mtu_err) {
		printk("[ble] MTU exchange submit failed (%d)\n", mtu_err);
	}
	stream_profile_connected();
}

static void security_changed(struct bt_conn *conn, bt_security_t level,
			     enum bt_security_err err)
{
	ARG_UNUSED(conn);
	printk("[ble] security level %d (err %d)\n", level, err);
}

static void disconnected(struct bt_conn *conn, uint8_t reason)
{
    status_read_invalidate(conn);
	printk("[ble] disconnected (0x%02x)\n", reason);
    k_spinlock_key_t key = k_spin_lock(&conn_lock);
    struct bt_conn *old = cur_conn;
    cur_conn = NULL;
    k_spin_unlock(&conn_lock, key);
    if (old) bt_conn_unref(old);
	imu_ccc_on = false;
	evt_ccc_on = false;
	stat_ccc_on = false;
	touch_ccc_on = false;
	touch_tx_disconnected();
	stream_profile_disconnected();
}

static void recycled(void)
{
	k_work_submit(&adv_work);
}

static void le_param_updated(struct bt_conn *conn, uint16_t interval,
                             uint16_t latency, uint16_t timeout)
{
    ARG_UNUSED(conn); ARG_UNUSED(interval); ARG_UNUSED(latency); ARG_UNUSED(timeout);
    stream_profile_link_updated();
}
static void le_phy_updated(struct bt_conn *conn, struct bt_conn_le_phy_info *info)
{
    ARG_UNUSED(conn); ARG_UNUSED(info);
    stream_profile_link_updated();
}
BT_CONN_CB_DEFINE(conn_cbs) = {
	.connected        = connected,
	.disconnected     = disconnected,
	.recycled         = recycled,
	.security_changed = security_changed,
	.le_param_updated = le_param_updated,
	.le_phy_updated = le_phy_updated,
};

void ble_set_command_handler(ble_command_cb_t cb)
{
	cmd_cb = cb;
}

bool ble_imu_subscribed(void)
{
	return imu_ccc_on;
}

uint16_t ble_max_payload(void)
{
    struct bt_conn *conn = conn_acquire();
    if (!conn) return 20;
    uint16_t size = bt_gatt_get_mtu(conn) - 3;
    bt_conn_unref(conn);
    return size;
}

static int notify_idx(uint16_t idx, const uint8_t *buf, uint16_t len)
{
    struct bt_conn *conn = conn_acquire();
    if (!conn) return -ENOTCONN;
    int rc = len > bt_gatt_get_mtu(conn) - 3 ? -EMSGSIZE :
        bt_gatt_notify(conn, &synoring_svc.attrs[idx], buf, len);
    bt_conn_unref(conn);
    return rc;
}

int ble_notify_imu(const uint8_t *b, uint16_t l)
{
	return imu_ccc_on ? notify_idx(2, b, l) : -EACCES;
}

int ble_notify_status(const uint8_t *b, uint16_t l)
{
	return stat_ccc_on ? notify_idx(5, b, l) : -EACCES;
}

int ble_notify_event(const uint8_t *b, uint16_t l)
{
	return evt_ccc_on ? notify_idx(10, b, l) : -EACCES;
}

static void touch_sent(struct bt_conn *conn, void *user_data)
{
	ARG_UNUSED(conn);
	((void (*)(void))user_data)();
}

int ble_notify_touch(const uint8_t *b, uint16_t l, void (*sent)(void))
{
	if (!touch_ccc_on) return -EACCES;
	struct bt_conn *conn = conn_acquire();
	if (!conn) return -ENOTCONN;
	struct bt_gatt_notify_params params = {
		.attr = &synoring_svc.attrs[13], .data = b, .len = l,
		.func = sent ? touch_sent : NULL, .user_data = (void *)sent,
	};
	int rc = l > bt_gatt_get_mtu(conn) - 3 ? -EMSGSIZE : bt_gatt_notify_cb(conn, &params);
	bt_conn_unref(conn);
	return rc;
}

bool ble_touch_subscribed(void)
{
	return touch_ccc_on;
}

int ble_service_init(void)
{
	int err = bt_enable(NULL);

	if (err) {
		printk("[ble] bt_enable %d\n", err);
		return err;
	}
	if (IS_ENABLED(CONFIG_BT_SETTINGS)) {
		devinfo_check_saved_name();
		settings_load();
	}
	err = devinfo_init();
	return err ? err : start_adv();
}

bool ble_connected(void) { return cur_conn != NULL; }
void ble_link(uint32_t *interval_us, uint32_t *latency, uint32_t *phy)
{
    struct bt_conn_info info;
    struct bt_conn *conn = conn_acquire();
    *interval_us = *latency = *phy = 0;
    if (conn && !bt_conn_get_info(conn, &info)) {
        *interval_us = info.le.interval * 1250U;
        *latency = info.le.latency;
        *phy = info.le.phy ? info.le.phy->tx_phy : 1;
    }
    if (conn) bt_conn_unref(conn);
}
int ble_request_link(uint16_t min, uint16_t max, uint16_t latency, uint8_t phy)
{
    struct bt_conn *conn = conn_acquire();
    if (!conn) return -ENOTCONN;
    struct bt_conn_info info;
    int rc = bt_conn_get_info(conn, &info);
    if (rc) { bt_conn_unref(conn); return rc; }
    int prc = 0;
    bool params_pending = info.le.interval < min || info.le.interval > max ||
                          info.le.latency != latency;
    if (params_pending) {
        struct bt_le_conn_param param = {min, max, latency, 600};
        rc = bt_conn_le_param_update(conn, &param);
    } else if (!info.le.phy || info.le.phy->tx_phy != phy || info.le.phy->rx_phy != phy) {
        // Windows can retain the old slow link when interval and PHY procedures
        // overlap. Request PHY only after the actual connection parameters settle.
        struct bt_conn_le_phy_param p = {.options = BT_CONN_LE_PHY_OPT_NONE,
                                        .pref_tx_phy = phy, .pref_rx_phy = phy};
        prc = bt_conn_le_phy_update(conn, &p);
    }
    bt_conn_unref(conn);
    printk("[ble] request ci=%u..%u latency=%u phy=%u: param=%d phy=%d\n",
           min, max, latency, phy, rc, prc);
    return (rc && rc != -EALREADY) ? rc : ((prc == -EALREADY) ? 0 : prc);
}
