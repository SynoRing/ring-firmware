"""Run the production link-request function against a procedure-collision stub."""
import os
import shutil
import subprocess
from pathlib import Path
import pytest
from test_profile_race import extract

ROOT = Path(__file__).resolve().parents[2]


def test_interval_settles_before_phy_update(tmp_path):
    cc = os.environ.get('CC') or shutil.which('gcc') or shutil.which('clang')
    if not cc:
        pytest.skip('host C compiler unavailable')
    source = (ROOT / 'src/ble_service.c').read_text(encoding='utf8')
    code = r'''
#include <stdint.h>
#include <stdbool.h>
#include <errno.h>
#include <assert.h>
struct bt_conn { int dummy; };
struct bt_conn_le_phy_info { uint8_t tx_phy, rx_phy; };
struct bt_conn_info { struct { uint16_t interval, latency; struct bt_conn_le_phy_info *phy; } le; };
struct bt_le_conn_param { uint16_t min, max, latency, timeout; };
struct bt_conn_le_phy_param { uint16_t options; uint8_t pref_tx_phy, pref_rx_phy; };
#define BT_CONN_LE_PHY_OPT_NONE 0
#define printk(...) ((void)0)
static struct bt_conn conn;
static struct bt_conn_le_phy_info phy = {1,1};
static struct bt_conn_info actual = {{318,4,&phy}};
static unsigned params_calls, phy_calls, unrefs;
static int params_error, phy_error, info_error;
static bool online = true, params_started;
static struct bt_conn *conn_acquire(void) { return online ? &conn : 0; }
static void bt_conn_unref(struct bt_conn *c) { (void)c; ++unrefs; }
static int bt_conn_get_info(struct bt_conn *c, struct bt_conn_info *i) { (void)c; *i=actual; return info_error; }
static int bt_conn_le_param_update(struct bt_conn *c, const struct bt_le_conn_param *p) {
    (void)c; assert(p->min==12 && p->max==12 && p->latency==0);
    ++params_calls; params_started=true; return params_error;
}
static int bt_conn_le_phy_update(struct bt_conn *c, const struct bt_conn_le_phy_param *p) {
    (void)c; assert(!params_started); assert(p->pref_tx_phy==2 && p->pref_rx_phy==2);
    ++phy_calls; return phy_error;
}
'''
    code += extract(source, 'int ble_request_link(')
    code += r'''
int main(void) {
    assert(ble_request_link(12,12,0,2)==0);
    assert(params_calls==1 && phy_calls==0 && unrefs==1);
    params_started=false; actual.le.interval=12; actual.le.latency=0;
    assert(ble_request_link(12,12,0,2)==0);
    assert(params_calls==1 && phy_calls==1 && unrefs==2);
    phy.tx_phy=phy.rx_phy=2;
    assert(ble_request_link(12,12,0,2)==0);
    assert(params_calls==1 && phy_calls==1);
    actual.le.latency=4; params_error=-EIO;
    assert(ble_request_link(12,12,0,2)==-EIO && phy_calls==1);
    params_started=false; actual.le.latency=0; phy.rx_phy=1; phy_error=-EALREADY;
    assert(ble_request_link(12,12,0,2)==0 && phy_calls==2);
    info_error=-EIO; assert(ble_request_link(12,12,0,2)==-EIO);
    online=false; assert(ble_request_link(12,12,0,2)==-ENOTCONN);
    return 0;
}
'''
    c, exe = tmp_path/'link.c', tmp_path/'link.exe'
    c.write_text(code, encoding='utf8')
    subprocess.run([cc,'-std=c11',str(c),'-o',str(exe)],check=True)
    subprocess.run([str(exe)],check=True)
