"""Replay contact/noise/dropout traces against the production C tracker."""
import os
import shutil
import subprocess
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]


def test_touch_traces(tmp_path):
    cc = os.environ.get("CC") or shutil.which("clang") or shutil.which("gcc")
    if not cc:
        pytest.skip("host C compiler unavailable")
    source = r'''
#include "touch_tracker.h"
#include <assert.h>
#include <stddef.h>
int main(void) {
    struct touch_tracker t = {0};
    int16_t idle[6] = {0,0,0,130,0,0};
    int16_t left[6] = {225,176,143,119,0,96};
    int16_t weak[6] = {160,70,0,0,0,0};
    int16_t empty[6] = {0};
    touch_tracker_update(&t,idle,true,0); assert(!t.active);
    touch_tracker_update(&t,weak,true,10); assert(!t.active);
    touch_tracker_update(&t,left,true,20);
    assert(t.active && t.position < 250); // Recorded left trace; remote CS3 ignored.
    touch_tracker_update(&t,weak,true,30); assert(t.active);
    int p=t.position;
    touch_tracker_update(&t,empty,true,40); assert(t.active && t.position==p);
    touch_tracker_update(&t,weak,true,70); assert(t.active);
    touch_tracker_update(&t,NULL,false,80); assert(t.active);
    touch_tracker_update(&t,NULL,false,119); assert(t.active);
    touch_tracker_update(&t,NULL,false,120); assert(!t.active && t.position==-1);
    int16_t thumb[6] = {82,181,212,255,202,213};
    for (unsigned ms=200; ms<12200; ms+=10) {
        touch_tracker_update(&t,thumb,true,ms); assert(t.active);
        assert(t.position>550 && t.position<650);
    }
    // No abrupt positional step when a neighbour crosses the noise floor.
    int16_t edge[6] = {255,50,0,0,0,0};
    touch_tracker_update(&t,edge,true,12300); assert(t.position==0);
    edge[1]=51;
    touch_tracker_update(&t,edge,true,12310); assert(t.position<=1);
    int16_t right[6] = {0,0,0,0,0,255};
    touch_tracker_update(&t,right,true,12320); assert(t.position==1000);
    touch_tracker_update(&t,empty,true,12330);
    touch_tracker_update(&t,empty,true,12370); assert(!t.active);
    // A previous contact must not make the ~130-count parasitic pad latch on.
    touch_tracker_update(&t,right,true,12400);
    touch_tracker_update(&t,idle,true,12410);
    touch_tracker_update(&t,idle,true,12450); assert(!t.active);
    touch_tracker_update(&t,right,true,0xfffffff0u);
    touch_tracker_update(&t,empty,true,0xfffffffau);
    touch_tracker_update(&t,empty,true,34); assert(!t.active);
    // Equal broad contact remains centered; mirror symmetry is preserved.
    int16_t broad[6] = {200,200,200,200,200,200};
    touch_tracker_update(&t,broad,true,50); assert(t.position==500);
    struct touch_config c = TOUCH_CONFIG_UNIFORM(75,55,25,40,3);
    assert(touch_config_valid(&c));
    t = (struct touch_tracker){0};
    int16_t card[6] = {0,0,83,0,0,0};
    touch_tracker_update_config(&t,card,true,100,&c);
    assert(t.active && t.position==400);
    c.hold_threshold=75; assert(!touch_config_valid(&c));
    c.hold_threshold=55; c.noise_floor=55; assert(!touch_config_valid(&c));
    c.noise_floor=25; c.sensitivity=4; assert(!touch_config_valid(&c));
    c.sensitivity=3; c.release_ms=251; assert(!touch_config_valid(&c));
    c.release_ms=0; assert(touch_config_valid(&c));
    touch_tracker_update_config(&t,empty,true,110,&c); assert(!t.active);
    // Per-electrode chip offsets: every sensitivity + offset must stay 0..3.
    c = (struct touch_config)TOUCH_CONFIG_UNIFORM(180,140,50,40,1);
    c.electrode_offset[0] = -1; c.electrode_offset[5] = 2; assert(touch_config_valid(&c));
    c.electrode_offset[0] = -2; assert(!touch_config_valid(&c));
    c.electrode_offset[0] = 0; c.electrode_offset[5] = 3; assert(!touch_config_valid(&c));
    c.electrode_offset[5] = 0;
    c.electrode_gain[2] = 24; assert(!touch_config_valid(&c));
    c.electrode_gain[2] = 401; assert(!touch_config_valid(&c));
    c.electrode_gain[2] = 400; assert(touch_config_valid(&c));
    c.electrode_gain[2] = 100;
    // A weak end electrode (45 % of the others) is not recognised alone...
    t = (struct touch_tracker){0};
    int16_t weak_end[6] = {100,0,0,0,0,0};
    touch_tracker_update_config(&t,weak_end,true,200,&c); assert(!t.active);
    // ...and drags a two-electrode contact towards its strong neighbour.
    int16_t between[6] = {90,200,0,0,0,0};
    touch_tracker_update_config(&t,between,true,210,&c);
    assert(t.active && t.position == 158);
    // With its gain it reaches the threshold and the pair reads as centred.
    c.electrode_gain[0] = 222;
    t = (struct touch_tracker){0};
    touch_tracker_update_config(&t,weak_end,true,220,&c);
    assert(t.active && t.position == 0);
    touch_tracker_update_config(&t,between,true,230,&c);
    assert(t.position == 100);
    // The noise floor applies to the scaled count as well: 30 raw is 66 scaled.
    int16_t floor[6] = {30,255,0,0,0,0};
    touch_tracker_update_config(&t,floor,true,240,&c);
    assert(t.position > 180 && t.position < 200);
    // A gain below 100 % suppresses an electrode that reads too high.
    c.electrode_gain[0] = 100; c.electrode_gain[3] = 50;
    t = (struct touch_tracker){0};
    int16_t hot[6] = {0,0,0,255,0,0};
    touch_tracker_update_config(&t,hot,true,250,&c); assert(!t.active);
    return 0;
}
'''
    c = tmp_path / "touch.c"
    exe = tmp_path / "touch.exe"
    c.write_text(source)
    subprocess.run([cc, "-std=c11", "-Wall", "-Wextra", "-Werror", "-I",
                    str(ROOT / "include"), str(c), str(ROOT / "src/touch_tracker.c"),
                    "-o", str(exe)], check=True)
    subprocess.run([str(exe)], check=True)


def test_touch_config_crc_and_no_long_hold_reset():
    import binascii
    import re

    source = (ROOT / "src/touch.c").read_text()
    block = re.search(r"mbr3_config\[128\] = \{(.*?)\};", source, re.S)[1]
    data = bytes(int(v, 16) for v in re.findall(r"0x([0-9A-Fa-f]{2})", block))
    assert len(data) == 128
    assert data[0x4F] & 0x30 == 0
    assert data[0x4F] & 1  # Driven shield remains enabled.
    assert binascii.crc_hqx(data[:126], 0xFFFF) == int.from_bytes(data[126:], "little")
