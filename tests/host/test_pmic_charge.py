"""Exercise production PMIC init: charge profile, retained bits and I2C failures."""
import os
import subprocess
from pathlib import Path

import pytest

from test_touch_save import find_cc

ROOT = Path(__file__).resolve().parents[2]
PREFIX = r'''
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <stdio.h>
#include <assert.h>
#include <errno.h>
#define BIT(n) (1U << (n))
#define printk(...) ((void)0)
static const void *bq_i2c;
static uint8_t regs[256];
static bool ready = true;
static int read_fail = -1, write_fail = -1, corrupt = -1;
static bool written[256];
static int device_is_ready(const void *p) { (void)p; return ready; }
static int rd(uint8_t reg, uint8_t *v) {
    if (reg == read_fail) return -EIO;
    *v = regs[reg] ^ ((reg == corrupt && written[reg]) ? 2 : 0);
    return 0;
}
static int wr(uint8_t reg, uint8_t v) {
    if (reg == write_fail) return -EIO;
    regs[reg] = v; written[reg] = true; return 0;
}
'''
SUFFIX = r'''
static void reset(void) {
    memset(regs, 0, sizeof(regs)); memset(written, 0, sizeof(written));
    ready = true; read_fail = write_fail = corrupt = -1;
    regs[0x14] = 0xa7; /* range=1, nondefault precharge and reserved bits */
    regs[0x15] = 0xd5; /* termination disabled, reserved bits set */
    regs[0x17] = 0x82; /* preserve TS and safety timer settings */
}
int main(void) {
    reset(); assert(pmic_init() == 0);
    assert(regs[0x13] * 1250 == 10000); /* uA */
    assert(regs[0x14] == 0x27); /* only range changed */
    assert(regs[0x15] == 0xcc); /* 6%, enabled, reserved bits preserved */
    assert(((regs[0x15] >> 1) & 31) * 10000 / 100 == 600);
    assert(regs[0x17] == 0x92 && regs[0x12] == 0x4b && regs[0x1d] == 0xe0);
    assert(pmic_init() == 0); /* repeat boot restores the same profile */
    reset(); regs[0x15] = 0x14; assert(pmic_init() == 0 && regs[0x15] == 0x0c);
    const int verified[] = {0x13, 0x14, 0x15, 0x17, 0x12, 0x1d};
    for (unsigned i = 0; i < sizeof(verified) / sizeof(verified[0]); i++) {
        reset(); corrupt = verified[i]; assert(pmic_init() == -EIO);
        reset(); write_fail = verified[i]; assert(pmic_init() == -EIO);
        reset(); read_fail = verified[i]; assert(pmic_init() == -EIO);
    }
    reset(); ready = false; assert(pmic_init() == -ENODEV);
    puts("PASS: 10mA/0.6mA, protection bits, restart, readback and I2C errors");
    return 0;
}
'''


def test_pmic_charge_configuration(tmp_path):
    cc = find_cc()
    if cc is None:
        pytest.skip("No host C compiler")
    source = (ROOT / "src/pmic.c").read_text(encoding="utf8")
    constants = source[source.index("#define BQ_ADDR"):source.index("/* PMIC bus")]
    init = source[source.index("static int pmic_configure_locked(void)"):source.index("int pmic_init(void)")]
    init = init.replace("static int pmic_configure_locked(void)", "int pmic_init(void)")
    path = tmp_path / "pmic.c"
    exe = tmp_path / ("pmic.exe" if os.name == "nt" else "pmic")
    path.write_text(PREFIX + constants + init + SUFFIX, encoding="utf8")
    subprocess.run([cc, "-std=c11", "-Wall", "-Wextra", "-Werror", str(path),
                    "-o", str(exe)], check=True)
    result = subprocess.run([str(exe)], capture_output=True, text=True)
    assert result.returncode == 0, result.stdout + result.stderr
