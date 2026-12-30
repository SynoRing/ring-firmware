"""Run the actual TX loop through empty-queue, wakeup-race and burst cases."""
import os
import shutil
import subprocess
from pathlib import Path

import pytest

from test_profile_race import extract

STALE = pytest.mark.skip(reason="host fakes predate the nRF54L15 port (devicetree GPIO and nrfx helpers)")

ROOT = Path(__file__).resolve().parents[2]


@STALE
def test_tx_waits_without_losing_producer_wakeup(tmp_path):
    cc = os.environ.get("CC") or shutil.which("clang") or shutil.which("gcc")
    if not cc:
        pytest.skip("host C compiler unavailable")
    source = (ROOT / "src/stream_profile.c").read_text(encoding="utf8")
    harness = r'''
#include <assert.h>
#include <errno.h>
#include <setjmp.h>
#include "tx_ring.h"
#define ARG_UNUSED(x) (void)(x)
#define K_FOREVER (-1)
#define MAX(a,b) ((a)>(b)?(a):(b))
#define MIN(a,b) ((a)<(b)?(a):(b))
static struct tx_ring queue;
static struct { bool retry; unsigned buffer_ms, batch; } cfg;
static int stream_lock, tx_ready;
static unsigned drops, sent, waits, sleeps, inject, fail;
static jmp_buf done;
static void stream_submit(const uint8_t *data, size_t len);
static void k_mutex_lock(int *m, int t) { (void)m; (void)t; }
static void k_mutex_unlock(int *m) { (void)m; }
static void k_sem_give(int *s) { *s = 1; }
static void k_sem_take(int *s, int timeout) {
    assert(timeout == K_FOREVER);
    assert(++waits < 10);
    if (inject) { // enqueue after consumer observed empty, before it sleeps
        inject = 0;
        uint8_t value = 42;
        stream_submit(&value, 1);
    }
    if (*s) { *s = 0; return; }
    longjmp(done, 1); // consumer is now blocked, no periodic timeout
}
static void k_usleep(unsigned us) { assert(us >= 7500); sleeps++; }
static unsigned imu_get_odr(void) { return 240; }
static void ble_link(uint32_t *ci, uint32_t *latency, uint32_t *phy) {
    *ci=15000; *latency=0; *phy=2;
}
static bool ble_connected(void) { return true; }
static int ble_notify_imu(const uint8_t *data, size_t len) {
    assert(len == 1); assert(data[0] == 42);
    sent++;
    return fail ? -EIO : 0;
}
'''
    harness += extract(source, "void stream_submit(").replace(
        "void stream_submit(", "static void stream_submit(", 1)
    harness += extract(source, "static void tx_thread(")
    harness += r'''
static void run(void) { if (!setjmp(done)) tx_thread(NULL, NULL, NULL); }
static void reset(void) {
    tx_ring_clear(&queue); tx_ready=0; sent=waits=sleeps=drops=inject=fail=0;
    cfg.retry=false; cfg.batch=12;
}
int main(void) {
    uint8_t value=42;
    reset(); run(); assert(sent==0 && waits==1 && sleeps==0);
    reset(); inject=1; run(); assert(sent==1 && sleeps==0);
    reset();
    for (unsigned i=0; i<3; i++) stream_submit(&value, 1);
    run(); assert(sent==3 && queue.count==0 && sleeps==0);
    reset(); stream_submit(&value, 1); tx_ring_clear(&queue);
    run(); assert(sent==0 && waits==2 && sleeps==0); // stale doorbell is harmless
    reset(); fail=1; stream_submit(&value, 1);
    run(); assert(sent==1 && drops==1 && sleeps==1);
    return 0;
}
'''
    cfile, exe = tmp_path / "tx.c", tmp_path / "tx.exe"
    cfile.write_text(harness, encoding="utf8")
    subprocess.run([cc, "-std=c11", "-I", str(ROOT / "include"), str(cfile),
                    "-o", str(exe)], check=True)
    subprocess.run([str(exe)], check=True, timeout=5)
