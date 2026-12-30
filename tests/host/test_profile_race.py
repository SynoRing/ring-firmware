"""Run production profile/CCC handlers in the reply-overwrite race ordering."""
import os
import re
import shutil
import subprocess
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]


def extract(source, signature):
    start = source.index(signature)
    opening = source.index("{", start)
    depth = 1
    end = opening + 1
    while depth:
        depth += (source[end] == "{") - (source[end] == "}")
        end += 1
    return source[start:end]


def test_ccc_transition_preserves_pending_command(tmp_path):
    cc = os.environ.get("CC") or shutil.which("gcc") or shutil.which("clang")
    if not cc:
        pytest.skip("host C compiler unavailable")
    src = (ROOT / "src/stream_profile.c").read_text(encoding="utf8")
    header = (ROOT / "include/stream_profile.h").read_text(encoding="utf8")
    definitions = r'''
#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>
#include <errno.h>
#include <assert.h>
typedef int synoring_StreamProfile;
enum { synoring_StreamProfile_PROFILE_IDLE=0, synoring_StreamProfile_PROFILE_CUSTOM=4 };
typedef struct { uint32_t batch_size, ci_min, ci_max, latency, phy, on_tx_full, buffer_ms, motion_gate_dps; } synoring_CustomProfile;
struct k_work { int unused; };
struct k_work_delayable { struct k_work work; };
static struct k_work_delayable link_work, applied_work, subscription_work;
static unsigned retry_count, link_attempts;
static int stream_lock, queue;
static bool ready=true, wanted=true, subscribed=true, profile_pending, record_boosted;
static uint32_t pending_id;
#define K_FOREVER 0
#define K_MSEC(x) (x)
#define ARRAY_SIZE(a) (sizeof(a)/sizeof((a)[0]))
static void k_mutex_lock(int *m, int t) { (void)m; (void)t; }
static void k_mutex_unlock(int *m) { (void)m; }
static int imu_fifo_configure(bool on, int batch) { (void)on; (void)batch; return 0; }
static void tx_ring_clear(int *q) { (void)q; }
static int ble_request_link(int a,int b,int c,int d) { (void)a;(void)b;(void)c;(void)d;return 0; }
static bool pmic_vin_present(void) { return true; }
static bool imu_subscribed = true;
static bool ble_imu_subscribed(void) { return imu_subscribed; }
static struct k_work_delayable *k_work_delayable_from_work(struct k_work *w) { return (void *)w; }
static void k_work_reschedule(struct k_work_delayable *w, int t) {
    (void)t; if (w == &subscription_work) ++retry_count;
}
'''
    definitions += re.search(r"struct stream_settings \{.*?\};", header, re.S)[0]
    definitions += "\n" + re.search(r"#define IDLE_SETTINGS .*", src)[0] + "\n"
    definitions += re.search(r"static const struct stream_settings presets\[\] = \{.*?\n\};",
                             src, re.S)[0]
    definitions += "\nstatic struct stream_settings cfg;\n"
    definitions += extract(src, "static synoring_StreamProfile default_profile(")
    definitions += extract(src, "int stream_profile_apply(")
    definitions += extract(src, "static void subscription_work_fn(")
    definitions += r'''
int main(void) {
    assert(stream_profile_apply(1, NULL, 17) == 0);
    assert(pending_id == 17 && profile_pending);
    assert(stream_profile_apply(2, NULL, 18) == -EBUSY);
    subscribed = false;  // CCC change races the delayed ProfileApplied event.
    subscription_work_fn(&subscription_work.work);
    assert(cfg.profile == 1 && pending_id == 17 && profile_pending);
    assert(retry_count == 1);
    profile_pending = false;  // Event for req 17 was sent.
    subscription_work_fn(&subscription_work.work);
    assert(cfg.profile == 0 && !wanted && pending_id == 0);
    // A user command may replace a pending automatic event (ID 0).
    subscribed = true;
    assert(stream_profile_apply(2, NULL, 19) == 0);
    assert(cfg.profile == 2 && pending_id == 19);
    // RECORD starts at 30-50 ms; stream_submit() boosts to 7.5-15 ms on backlog.
    assert(cfg.batch == 12 && cfg.ci_min == 24 && cfg.ci_max == 40 && !record_boosted);
    assert(cfg.latency == 0 && cfg.phy == 2 && cfg.retry);
    assert(cfg.buffer_ms == 3000 && cfg.gate_dps == 0);
    // IDLE: 30-45 ms with latency 30 (sleeps up to 1.4 s, sends within 45 ms).
    profile_pending = false; subscribed = false;
    subscription_work_fn(&subscription_work.work);
    assert(cfg.profile == 0 && cfg.ci_min == 24 && cfg.ci_max == 36 && cfg.latency == 30);
    assert((uint32_t)cfg.ci_max * (cfg.latency + 1) * 1250 < 2000000);  // Apple: <= 2 s
    assert(cfg.touch_ms == 40);
    // A touch-only subscription stays on the IDLE link; an IMU one leaves it.
    profile_pending = false; subscribed = true; imu_subscribed = false;
    subscription_work_fn(&subscription_work.work);
    assert(cfg.profile == 0 && !profile_pending);
    imu_subscribed = true;
    subscription_work_fn(&subscription_work.work);
    assert(cfg.profile == 1 && cfg.latency == 0);  // REALTIME on VIN
    return 0;
}
'''
    c, exe = tmp_path / "profile.c", tmp_path / "profile.exe"
    c.write_text(definitions, encoding="utf8")
    subprocess.run([cc, "-std=c11", str(c), "-o", str(exe)], check=True)
    subprocess.run([str(exe)], check=True)
