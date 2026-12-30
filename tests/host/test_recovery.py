"""Exercise the start-up recovery record: retained-byte layout and the retry budget."""
import os
import shutil
import subprocess
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]


def test_recovery_record(tmp_path):
    cc = os.environ.get("CC") or shutil.which("gcc") or shutil.which("clang")
    if not cc:
        pytest.skip("host C compiler unavailable")
    source = r'''
#include "recovery.h"
#include <assert.h>
int main(void) {
    // Power-on leaves the retained byte at 0: nothing recorded, full budget.
    struct recovery_record r = recovery_decode(0);
    assert(r.cause == RECOVERY_NONE && r.init_resets == 0 && r.assert_resets == 0);

    // Every byte survives a decode/encode round trip, so no field leaks into another.
    for (int reg = 0; reg < 256; reg++) {
        struct recovery_record x = recovery_decode((uint8_t)reg);
        assert(recovery_encode(&x) == reg);
    }

    // An init failure resets RECOVERY_INIT_RETRIES times in a row, then no more.
    for (int i = 1; i <= RECOVERY_INIT_RETRIES; i++) {
        assert(recovery_note(&r, RECOVERY_PMIC_INIT));
        assert(r.cause == RECOVERY_PMIC_INIT && r.init_resets == i);
        r = recovery_decode(recovery_encode(&r));   // across the reset
        r.cause = RECOVERY_NONE;                    // consumed by the next boot
    }
    uint8_t spent = recovery_encode(&r);
    assert(!recovery_note(&r, RECOVERY_PMIC_INIT));
    assert(recovery_encode(&r) == spent);           // a refusal changes nothing
    // PMIC and BLE init failures draw on the same budget.
    assert(!recovery_note(&r, RECOVERY_BLE_INIT));
    assert(recovery_encode(&r) == spent);

    // A radio assert always resets, even with the init budget spent...
    for (int i = 1; i <= 40; i++) {
        assert(recovery_note(&r, RECOVERY_RADIO_ASSERT));
        assert(r.cause == RECOVERY_RADIO_ASSERT);
        // ...its count saturates and never spills into the other fields.
        assert(r.assert_resets == (i < RECOVERY_ASSERT_COUNT_MAX ? i : RECOVERY_ASSERT_COUNT_MAX));
        assert(r.init_resets == RECOVERY_INIT_RETRIES);
        r = recovery_decode(recovery_encode(&r));
    }

    // Radio asserts do not use up the init budget.
    r = recovery_decode(0);
    for (int i = 0; i < 20; i++) assert(recovery_note(&r, RECOVERY_RADIO_ASSERT));
    assert(r.init_resets == 0 && recovery_note(&r, RECOVERY_BLE_INIT) && r.init_resets == 1);

    // "No cause" is not a reason to reset.
    r = recovery_decode(0);
    assert(!recovery_note(&r, RECOVERY_NONE) && recovery_encode(&r) == 0);
    return 0;
}
'''
    c = tmp_path / "recovery.c"
    exe = tmp_path / "recovery.exe"
    c.write_text(source)
    subprocess.run([cc, "-std=c11", "-Wall", "-Wextra", "-Werror", "-I",
                    str(ROOT / "include"), str(c), str(ROOT / "src/recovery_core.c"),
                    "-o", str(exe)], check=True)
    subprocess.run([str(exe)], check=True)
