"""Exercise the production state-of-charge estimate: curve, charger compensation, smoothing."""
import os
import shutil
import subprocess
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]


def test_battery_soc_estimate(tmp_path):
    cc = os.environ.get("CC") or shutil.which("gcc") or shutil.which("clang")
    if not cc:
        pytest.skip("host C compiler unavailable")
    source = r'''
#include "battery_soc.h"
#include <assert.h>
static struct battery_soc s;
static void fresh(void) { s = (struct battery_soc){0}; }
static void feed(int mv, int ua, bool vin, bool done, int n) {
    struct battery_soc_sample in = {(uint16_t)mv, (uint32_t)ua, vin, done};
    while (n--) battery_soc_update(&s, &in);
}
int main(void) {
    // Reference curve: clamped at both ends, exact on its points, never falling.
    assert(battery_soc_lookup(-5) == 0 && battery_soc_lookup(3000) == 0);
    assert(battery_soc_lookup(3300) == 1 && battery_soc_lookup(3610) == 5);
    assert(battery_soc_lookup(3822) == 50 && battery_soc_lookup(3836) == 53);
    assert(battery_soc_lookup(4342) == 100 && battery_soc_lookup(5000) == 100);
    for (int mv = 2900; mv < 4400; mv++)
        assert(battery_soc_lookup(mv) <= battery_soc_lookup(mv + 1));

    // On battery the first sample is taken as it is.
    fresh(); feed(3822, 0, false, false, 1); assert(s.valid && s.pct == 50);
    // A one-point difference is ignored.
    feed(3828, 0, false, false, 20); assert(s.pct == 50);
    // A large step is followed by one point per sample, then settles.
    feed(3610, 0, false, false, 10); assert(s.pct == 40);
    feed(3610, 0, false, false, 60); assert(s.pct >= 5 && s.pct <= 6);
    // An empty cell reaches 0.
    feed(3000, 0, false, false, 20); assert(s.pct == 0);

    // Charging at 5 mA lifts the terminal by about 81 mV: same answer as on battery.
    fresh(); feed(3904, 5000, true, false, 1); assert(s.pct == 50);
    // Plugging in restarts the filter instead of averaging across the step.
    fresh(); feed(3822, 0, false, false, 5); feed(3904, 5000, true, false, 1); assert(s.pct == 50);
    // Constant-voltage taper is not full yet, and never shows 100.
    fresh(); feed(4345, 3000, true, false, 1); assert(s.pct == 97);
    fresh(); feed(4400, 700, true, false, 1); assert(s.pct == 99);
    // Full: the charger says so...
    fresh(); feed(4200, 3000, true, true, 1); assert(s.pct == 100);
    // ...or it cannot (DPPM loop active) but the cell is at the top and takes no current.
    fresh(); feed(4328, 20, true, false, 1); assert(s.pct == 100);
    // No charge current far below the regulation voltage is a stopped charger, not a full cell.
    fresh(); feed(3900, 0, true, false, 1); assert(s.pct < 70);
    // From 99 the last point is taken without the two-point dead band.
    fresh(); feed(4345, 700, true, false, 1); assert(s.pct == 99);
    feed(4345, 700, true, true, 1); assert(s.pct == 100);
    return 0;
}
'''
    c = tmp_path / "soc.c"
    exe = tmp_path / "soc.exe"
    c.write_text(source)
    subprocess.run([cc, "-std=c11", "-Wall", "-Wextra", "-Werror", "-I",
                    str(ROOT / "include"), str(c), str(ROOT / "src/battery_soc.c"),
                    "-o", str(exe)], check=True)
    subprocess.run([str(exe)], check=True)
