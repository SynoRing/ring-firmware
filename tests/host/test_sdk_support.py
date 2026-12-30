"""Compile the production UTF-8 validator and TX ring on the host."""
import os
import shutil
import subprocess
import tempfile
from pathlib import Path
import pytest

ROOT = Path(__file__).resolve().parents[2]


def test_name_and_record_queue():
    cc = os.environ.get("CC") or shutil.which("gcc") or shutil.which("clang")
    if not cc:
        pytest.skip("host C compiler unavailable")
    source = r'''
#include "device_name.h"
#include "tx_ring.h"
#include <assert.h>
int main(void) {
    assert(device_name_validate("RingV1-1234", 11) == 0);
    assert(device_name_validate("", 0) == -1);
    assert(device_name_validate("abcdefghijklmnopqrstuvwxyz!", 27) == -1);
    assert(device_name_validate("\xe6\x88\x92\xe6\x8c\x87", 6) == 0);
    assert(device_name_validate("a\nb", 3) == -2);
    assert(device_name_validate("a\0b", 3) == -2);
    assert(device_name_validate("\xc0\xaf", 2) == -2);
    assert(device_name_validate("\xed\xa0\x80", 3) == -2);
    assert(device_name_validate("\xf4\x90\x80\x80", 4) == -2);
    assert(device_name_validate("\xe6\x88", 2) == -2);
    static struct tx_ring r;
    for (int cycle = 0; cycle < 4; cycle++) {
        for (unsigned char i = 0; i < 80; i++)
            assert(tx_ring_push(&r, &i, 1, 64) == (i >= 64));
        for (int i = 16; i < 80; i++) {
            assert(tx_ring_front(&r)->data[0] == i);
            tx_ring_pop(&r);
        }
        assert(tx_ring_front(&r) == NULL);
    }
    return 0;
}
'''
    with tempfile.TemporaryDirectory() as tmp:
        c = Path(tmp) / "test.c"
        exe = Path(tmp) / "test.exe"
        c.write_text(source)
        subprocess.run([cc, "-std=c11", "-I", str(ROOT / "include"), str(c),
                        str(ROOT / "src/device_name.c"), "-o", str(exe)], check=True)
        subprocess.run([str(exe)], check=True)
