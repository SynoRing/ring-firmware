"""Exercise the actual provision() C function with transient/busy I2C responses.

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
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <errno.h>
#define MBR3_ADDR 0x37
#define REG_SENSOR_EN 0
#define REG_CTRL_CMD 0x86
#define REG_CTRL_CMD_STATUS 0x88
#define CMD_SAVE_CHECK_CRC 2
#define printk(...) ((void)0)
static const void *i2c_dev;
static const uint8_t mbr3_config[128] = {0};
static int mode, polls, resets;
static int64_t elapsed;
static int64_t k_uptime_get(void) { return elapsed; }
static void k_msleep(int ms) { elapsed += ms; }
static int i2c_write(const void *d, const uint8_t *p, unsigned n, int a) { return 0; }
static int i2c_reg_write_byte(const void *d, int a, int r, int v) { return 0; }
static int i2c_reg_read_byte(const void *d, int a, int reg, uint8_t *value) {
    if (reg == REG_CTRL_CMD) {
        polls++;
        *value = 0; /* Failed reads must not be mistaken for completion. */
        if (mode == 1 || (mode == 0 && polls <= 5)) return -EIO;
        if (mode == 2) *value = CMD_SAVE_CHECK_CRC;
        return 0;
    }
    *value = mode == 3 ? 1 : 0;
    return 0;
}
static int mbr3_reset(void) { resets++; return 0; }
'''

SUFFIX = r'''
static int check(int scenario, int expected, const char *name) {
    mode = scenario; polls = resets = 0; elapsed = 0;
    int result = provision();
    if (result != expected || (expected != 0 && resets != 0) ||
        (expected == 0 && resets != 1) ||
        (scenario == 0 && (polls != 6 || elapsed != 120)) ||
        ((scenario == 1 || scenario == 2) && (elapsed < 500 || elapsed > 540))) {
        fprintf(stderr, "%s failed: rc=%d polls=%d elapsed=%lld resets=%d\n",
                name, result, polls, (long long)elapsed, resets);
        return 1;
    }
    printf("PASS: %s\n", name);
    return 0;
}
int main(void) {
    if (check(0, 0, "temporary NACK then successful save")) return 1;
    if (check(1, -ETIMEDOUT, "persistent NACK times out without reset")) return 1;
    if (check(2, -ETIMEDOUT, "permanently busy command times out")) return 1;
    if (check(3, -EIO, "NVM error remains a failure")) return 1;
    if (check(4, 0, "immediate completion succeeds")) return 1;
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
    source = (REPO / "src/touch.c").read_text(encoding="utf-8")
    # The retry wrapper provision() uses, taken from the same source.
    retry = source[source.index("#define LP_I2C_TRIES"):source.index("\n\n", source.index("#define MBR3_RETRY"))]
    body = retry + "\n" + source[source.index("static int provision(void)"):
                                 source.index("\nstatic uint32_t device_id;")]
    with tempfile.TemporaryDirectory(prefix="touch-save-") as tmp:
        scratch = Path(tmp)
        path = scratch / "provision.c"
        binary = scratch / ("provision.exe" if os.name == "nt" else "provision")
        path.write_text(PREFIX + body + SUFFIX, encoding="utf-8")
        subprocess.run([cc, "-std=c11", str(path), "-o", str(binary)], check=True)
        return subprocess.run([str(binary)], capture_output=True, text=True)


def test_provision_handles_transient_and_busy_i2c():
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
