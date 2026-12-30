"""Exercise production power defaults and the settings loader with existing saved settings."""
import subprocess
from pathlib import Path

import pytest

from test_touch_save import find_cc

STALE = pytest.mark.skip(reason="host fakes predate the nRF54L15 port (devicetree GPIO and nrfx helpers)")

REPO = Path(__file__).resolve().parents[2]


@STALE
def test_power_defaults_and_existing_nvs(tmp_path):
    cc = find_cc()
    if cc is None:
        pytest.skip("No host C compiler")
    source = (REPO / "src/power.c").read_text(encoding="utf-8")
    body = source[source.index("static synoring_SetPowerPolicy policy ="):
                  source.index("SETTINGS_STATIC_HANDLER_DEFINE(")]
    # Host stand-ins for the protobuf types; no generated files are changed.
    prefix = r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>
#include <string.h>
#include <errno.h>
typedef struct {
    uint32_t idle_timeout_s;
    bool wake_on_touch, wake_on_motion, low_battery_standby;
} synoring_SetPowerPolicy;
typedef int synoring_PowerAction;
typedef struct {
    int wake_reason;
    synoring_PowerAction last_off_reason;
    bool has_last_off;
} synoring_PowerState;
typedef int atomic_t;
typedef int (*settings_read_cb)(void *, void *, size_t);
static int reads;
static int read_saved(void *arg, void *dest, size_t size) {
    reads++;
    memcpy(dest, arg, size);
    return (int)size;
}
'''
    suffix = r'''
static void expect(synoring_SetPowerPolicy expected) {
    assert(policy.idle_timeout_s == expected.idle_timeout_s);
    assert(policy.wake_on_touch == expected.wake_on_touch);
    assert(policy.wake_on_motion == expected.wake_on_motion);
    assert(policy.low_battery_standby == expected.low_battery_standby);
}
int main(void) {
    const synoring_SetPowerPolicy defaults = {600, true, false, true};
    expect(defaults); /* No saved record: touch-only, unchanged idle/low battery. */
    synoring_SetPowerPolicy legacy = {600, true, true, true};
    synoring_SetPowerPolicy original = legacy;
    assert(load_setting("policy", sizeof(legacy), read_saved, &legacy) == 0);
    expect(original); /* Old motion-enabled policy still wins. */
    assert(!memcmp(&legacy, &original, sizeof(legacy)) && reads == 1);
    synoring_SetPowerPolicy custom = {120, false, true, false};
    assert(load_setting("policy", sizeof(custom), read_saved, &custom) == 0);
    expect(custom);
    assert(load_setting("policy", sizeof(custom) - 1, read_saved, &custom) == -EINVAL);
    expect(custom);
    assert(reads == 2);
    /* No settings write/delete API is provided: loading must not migrate stored settings. */
    return 0;
}
'''
    cfile, exe = tmp_path / "power.c", tmp_path / "power.exe"
    cfile.write_text(prefix + body + suffix, encoding="utf-8")
    subprocess.run([cc, "-std=c11", str(cfile), "-o", str(exe)], check=True)
    subprocess.run([str(exe)], check=True)
