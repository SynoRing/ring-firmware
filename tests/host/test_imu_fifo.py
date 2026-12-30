"""Feed tagged FIFO words to the production parser (src/imu_fifo.c)."""
import os
import shutil
import subprocess
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]


def test_imu_fifo_parser(tmp_path):
    cc = os.environ.get("CC") or shutil.which("clang") or shutil.which("gcc")
    if not cc:
        pytest.skip("host C compiler unavailable")
    source = r'''
#include "imu_fifo.h"
#include <assert.h>
#include <string.h>

static unsigned n;
static uint8_t fifo[64 * IMU_FIFO_WORD_BYTES];
static void word(uint8_t tag, uint8_t slot, uint16_t x, uint16_t y, uint16_t z) {
    uint8_t *w = fifo + n++ * IMU_FIFO_WORD_BYTES;
    w[0] = (uint8_t)(tag << 3 | (slot & 3) << 1);
    w[1] = x & 0xff; w[2] = x >> 8; w[3] = y & 0xff; w[4] = y >> 8; w[5] = z & 0xff; w[6] = z >> 8;
}
static void slot(uint8_t s, int16_t base, int quat) {
    word(IMU_FIFO_TAG_GYRO, s, (uint16_t)base, (uint16_t)(base + 1), (uint16_t)(base + 2));
    word(IMU_FIFO_TAG_ACCEL, s, (uint16_t)-base, (uint16_t)(-base - 1), (uint16_t)(-base - 2));
    word(IMU_FIFO_TAG_TIMESTAMP, s, (uint16_t)(base * 10), 0, 0);
    /* Half floats: 0x3800 = 0.5, 0xb400 = -0.25, 0x0000 = 0. */
    if (quat) word(IMU_FIFO_TAG_GAME_ROTATION, s, 0x3800, 0xb400, 0x0000);
}

int main(void) {
    struct imu_fifo_parser p;
    struct imu_fifo_sample out[IMU_FIFO_MAX_SAMPLES];

    /* Half-float conversion, including saturation and tiny values. */
    assert(imu_fifo_half_to_q15(0x0000) == 0);
    assert(imu_fifo_half_to_q15(0x8000) == 0);
    assert(imu_fifo_half_to_q15(0x3c00) == 32767);   /* 1.0 */
    assert(imu_fifo_half_to_q15(0xbc00) == -32767);  /* -1.0 */
    assert(imu_fifo_half_to_q15(0x3800) == 16384);   /* 0.5 rounds up from 16383.5 */
    assert(imu_fifo_half_to_q15(0xb400) == -8192);   /* -0.25 */
    assert(imu_fifo_half_to_q15(0x4000) == 32767);   /* 2.0 saturates */
    assert(imu_fifo_half_to_q15(0x7c00) == 32767);   /* +inf saturates */
    assert(imu_fifo_half_to_q15(0x0001) == 0);       /* subnormal */
    assert(imu_fifo_half_to_q15(0x0400) == 2);       /* 2^-14 * 32767 = 2.0 */

    /* Plain accel + gyro + timestamp slots: values and order survive. */
    imu_fifo_parser_reset(&p); n = 0;
    slot(0, 100, 0); slot(1, 200, 0);
    assert(imu_fifo_parse(&p, fifo, n, out, IMU_FIFO_MAX_SAMPLES) == 2);
    assert(out[0].gyro[0] == 100 && out[0].gyro[2] == 102 && out[0].accel[0] == -100);
    assert(out[1].gyro[1] == 201 && out[1].accel[2] == -202);
    assert(out[0].quat[0] == 0 && out[0].quat[1] == 0 && out[0].quat[2] == 0);
    assert(p.timestamp_ticks == 2000);

    /* A quaternion after accel/gyro in the same slot lands on that sample. */
    imu_fifo_parser_reset(&p); n = 0;
    slot(0, 10, 1); slot(1, 20, 1);
    assert(imu_fifo_parse(&p, fifo, n, out, IMU_FIFO_MAX_SAMPLES) == 2);
    assert(out[0].quat[0] == 16384 && out[0].quat[1] == -8192 && out[0].quat[2] == 0);
    assert(out[1].quat[0] == 16384);

    /* Fusion at half the sample rate: the value repeats on the next sample. */
    imu_fifo_parser_reset(&p); n = 0;
    slot(0, 10, 1); slot(1, 20, 0); slot(2, 30, 0);
    assert(imu_fifo_parse(&p, fifo, n, out, IMU_FIFO_MAX_SAMPLES) == 3);
    assert(out[1].quat[0] == 16384 && out[2].quat[1] == -8192);

    /* A time slot split across two reads is completed by the second read. */
    imu_fifo_parser_reset(&p); n = 0;
    slot(0, 10, 0);
    word(IMU_FIFO_TAG_GYRO, 1, 7, 8, 9);
    assert(imu_fifo_parse(&p, fifo, n, out, IMU_FIFO_MAX_SAMPLES) == 1);
    n = 0;
    word(IMU_FIFO_TAG_ACCEL, 1, 1, 2, 3);
    assert(imu_fifo_parse(&p, fifo, n, out, IMU_FIFO_MAX_SAMPLES) == 1);
    assert(out[0].gyro[0] == 7 && out[0].accel[2] == 3);

    /* A lost word does not pair gyro and accel from different slots. */
    imu_fifo_parser_reset(&p); n = 0;
    word(IMU_FIFO_TAG_GYRO, 0, 1, 1, 1);
    word(IMU_FIFO_TAG_ACCEL, 1, 2, 2, 2);
    word(IMU_FIFO_TAG_GYRO, 1, 3, 3, 3);
    assert(imu_fifo_parse(&p, fifo, n, out, IMU_FIFO_MAX_SAMPLES) == 1);
    assert(out[0].gyro[0] == 3 && out[0].accel[0] == 2);

    /* Unknown tags are skipped; output capacity is never exceeded. */
    imu_fifo_parser_reset(&p); n = 0;
    word(0x19, 0, 9, 9, 9);
    for (int i = 0; i < 4; i++) slot((uint8_t)i, (int16_t)(i + 1), 0);
    assert(imu_fifo_parse(&p, fifo, n, out, 3) == 3);
    assert(p.dropped == 1 && out[2].gyro[0] == 3);
    return 0;
}
'''
    src = tmp_path / "imu_fifo_test.c"
    src.write_text(source)
    exe = tmp_path / "imu_fifo_test"
    subprocess.run([cc, "-std=c11", "-Wall", "-Wextra", "-Werror", "-I", str(ROOT / "include"),
                    str(src), str(ROOT / "src/imu_fifo.c"), "-o", str(exe)], check=True)
    subprocess.run([str(exe)], check=True)
