"""Exercise production warning logic with droop, recharge and I/O fault traces."""
import os
import shutil
import subprocess
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]


def test_battery_warning_traces(tmp_path):
    cc = os.environ.get("CC") or shutil.which("gcc") or shutil.which("clang")
    if not cc:
        pytest.skip("host C compiler unavailable")
    source = r'''
#include "battery_warning.h"
#include <assert.h>
static struct battery_warning w;
static void tick(int mv, bool adc, bool pmic, bool vin, bool uvlo, int n) {
    struct battery_observation s = {mv, adc, pmic, vin, uvlo};
    while (n--) battery_warning_update(&w, &s);
}
int main(void) {
    tick(3000, true, true, false, false, 10); assert(!w.low);
    tick(2800, true, true, false, false, 2); assert(!w.low);
    tick(0, false, false, false, false, 1); assert(!w.low);
    tick(2800, true, true, false, false, 2); assert(!w.low);
    tick(3000, true, true, false, false, 1); assert(!w.low);
    tick(2900, true, true, false, false, 5); assert(!w.low);
    tick(2899, true, false, false, false, 3); assert(w.low && w.sources == 1);
    tick(0, false, false, false, false, 8); assert(w.low);
    tick(2969, true, true, false, false, 8); assert(w.low);
    tick(2970, true, true, false, false, 4); assert(w.low);
    tick(2970, true, true, false, false, 1); assert(!w.low && !w.sources);
    // UVLO can arrive just before hardware cutoff: do not wait for VDD droop.
    tick(3000, true, true, false, true, 1); assert(w.low && w.sources == 2);
    tick(2800, true, true, false, true, 3); assert(w.sources == 3);
    tick(3000, true, false, false, false, 6); assert(w.low);
    // Charger connection must be confirmed; transient VIN does not clear.
    tick(3000, true, true, true, true, 4); assert(w.low);
    tick(2800, true, true, false, true, 1); assert(w.low);
    tick(3000, true, true, true, true, 5); assert(!w.low && !w.sources);
    // Depleted cell while charging is not a discharging battery warning.
    tick(2800, true, true, true, true, 8); assert(!w.low);
    // Bus failures do not masquerade as a live UVLO fault.
    tick(3000, true, false, false, true, 8); assert(!w.low);
    return 0;
}
'''
    c = tmp_path / "warning.c"
    exe = tmp_path / "warning.exe"
    c.write_text(source)
    subprocess.run([cc, "-std=c11", "-Wall", "-Wextra", "-Werror", "-I",
                    str(ROOT / "include"), str(c), str(ROOT / "src/battery_warning.c"),
                    "-o", str(exe)], check=True)
    subprocess.run([str(exe)], check=True)
