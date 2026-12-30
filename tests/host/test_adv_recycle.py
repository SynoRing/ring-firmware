"""Exercise actual advertising callbacks against the documented connection lifetime.

Run submitted work immediately to cover a scheduler that runs it before the
Bluetooth stack drops its own connection reference. No target hardware required.

Needs a host C compiler: honours $CC, else looks for gcc / cc / clang on PATH.
Runs under pytest (skips cleanly without a compiler) or directly as a script.
"""
import os
import shutil
import subprocess
import tempfile
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]

PREFIX = r'''
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <errno.h>
#include <string.h>
struct bt_data { int dummy; };
#define BT_LE_AD_GENERAL 0
#define BT_LE_AD_NO_BREDR 0
#define BT_DATA_FLAGS 0
#define BT_DATA_NAME_COMPLETE 0
#define BT_DATA_BYTES(...) {0}
#define BT_DATA(...) {0}
static const char *bt_get_name(void) { return "RingV1-TEST"; }
static void stream_profile_disconnected(void) {}
static void touch_tx_disconnected(void) {}
static void stream_profile_link_updated(void) {}
struct bt_conn_le_phy_info {int unused;};
#define ARG_UNUSED(x) ((void)(x))
#define ARRAY_SIZE(x) (sizeof(x) / sizeof((x)[0]))
#define printk(...) ((void)0)
#define BT_LE_ADV_CONN_FAST_2 0
struct bt_conn { int refs; };
static unsigned status_invalidations;
static void status_read_invalidate(struct bt_conn *c) { (void)c; ++status_invalidations; }
typedef int k_spinlock_key_t;
struct k_spinlock { int unused; };
static struct k_spinlock conn_lock;
static int k_spin_lock(struct k_spinlock *l) { return 0; }
static void k_spin_unlock(struct k_spinlock *l, int key) {}
static struct bt_conn slot;
static struct bt_conn *cur_conn;
static volatile bool imu_ccc_on, evt_ccc_on, stat_ccc_on, touch_ccc_on;
static int ad[1], starts, allocation_failures;
static bool advertising;
struct k_work { void (*handler)(struct k_work *); };
#define K_WORK_DEFINE(name, handler_fn) struct k_work name = {handler_fn}
static void k_work_init(struct k_work *w, void (*fn)(struct k_work *)) { w->handler = fn; }
static int k_work_submit(struct k_work *w) { w->handler(w); return 1; }
static int bt_le_adv_start(int param, const struct bt_data *data, unsigned count, void *sd, int n) {
    starts++;
    if (slot.refs) { allocation_failures++; return -ENOMEM; }
    advertising = true;
    return 0;
}
static void bt_conn_unref(struct bt_conn *c) { c->refs--; }
static void connected(struct bt_conn *c, uint8_t err) {}
static void security_changed(void) {}
struct callbacks {
    void (*connected)(struct bt_conn *, uint8_t);
    void (*disconnected)(struct bt_conn *, uint8_t);
    void (*recycled)(void);
    void (*security_changed)(void);
    void (*le_param_updated)(struct bt_conn *, uint16_t, uint16_t, uint16_t);
    void (*le_phy_updated)(struct bt_conn *, struct bt_conn_le_phy_info *);
};
#define BT_CONN_CB_DEFINE(name) struct callbacks name
'''

SUFFIX = r'''
static void reset_scenario(void) {
    starts = allocation_failures = 0; advertising = false;
    status_invalidations = 0;
    slot.refs = 2; cur_conn = &slot;  /* app reference + stack reference */
    imu_ccc_on = evt_ccc_on = stat_ccc_on = touch_ccc_on = true;
    k_work_init(&adv_work, adv_work_handler);
}
static void stack_releases(void) {
    slot.refs--;
    if (slot.refs == 0 && conn_cbs.recycled) conn_cbs.recycled();
}
static int disconnect_cycle(void) {
    reset_scenario();
    conn_cbs.disconnected(&slot, 0x13);
    if (cur_conn || slot.refs != 1 || imu_ccc_on || evt_ccc_on || stat_ccc_on || touch_ccc_on || status_invalidations != 1) {
        fprintf(stderr, "disconnect cleanup incorrect\n"); return 1;
    }
    stack_releases();
    if (!advertising || allocation_failures || starts != 1) {
        fprintf(stderr, "advertising lost: starts=%d ENOMEM=%d advertising=%d\n",
                starts, allocation_failures, advertising); return 1;
    }
    return 0;
}
int main(void) {
    if (disconnect_cycle()) return 1;
    puts("PASS: early work scheduling waits for final stack reference release");
    for (int i = 0; i < 100; i++) if (disconnect_cycle()) return 1;
    puts("PASS: 100 connection/disconnection lifetimes recover advertising");
    reset_scenario();
    if (conn_cbs.recycled) conn_cbs.recycled();
    if (starts) { fputs("advertised while connected\n", stderr); return 1; }
    puts("PASS: recycling notification does not restart while connected");
    reset_scenario();
    cur_conn = NULL; slot.refs = 1; /* failed connection, no app reference */
    stack_releases();
    if (!advertising || starts != 1) {
        fputs("failed establishment did not recover\n", stderr); return 1;
    }
    puts("PASS: failed connection establishment recovers after recycling");
    return 0;
}
'''


def find_cc():
    """$CC if set, else the first of gcc/cc/clang on PATH; None if nothing."""
    cc = os.environ.get("CC")
    if cc:
        return cc
    for name in ("gcc", "cc", "clang"):
        found = shutil.which(name)
        if found:
            return found
    return None


def run_extracted(cc):
    source = (REPO / "src/ble_service.c").read_text(encoding="utf-8")
    advertising = source[source.index("static int start_adv(void)"):
                         source.index("static struct bt_gatt_exchange_params")]
    callbacks = source[source.index("static void disconnected("):
                       source.index("void ble_set_command_handler(")]
    with tempfile.TemporaryDirectory(prefix="adv-recycle-") as tmp:
        scratch = Path(tmp)
        path = scratch / "callbacks.c"
        binary = scratch / ("callbacks.exe" if os.name == "nt" else "callbacks")
        path.write_text(PREFIX + advertising + callbacks + SUFFIX, encoding="utf-8")
        subprocess.run([cc, "-std=c11", str(path), "-o", str(binary)], check=True)
        return subprocess.run([str(binary)], capture_output=True, text=True)


def test_advertising_recovers_after_recycle():
    cc = find_cc()
    if cc is None:
        import pytest
        pytest.skip("no host C compiler (set CC or put gcc/cc/clang on PATH)")
    result = run_extracted(cc)
    assert result.returncode == 0, result.stderr
    print(result.stdout, end="")


if __name__ == "__main__":
    _cc = find_cc()
    if _cc is None:
        raise SystemExit("no host C compiler (set CC or put gcc/cc/clang on PATH)")
    _r = run_extracted(_cc)
    print(_r.stdout, end="")
    raise SystemExit(_r.returncode if _r.returncode else 0)
