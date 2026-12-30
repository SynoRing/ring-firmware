#include "imu_fifo.h"

#include <string.h>

static uint16_t le16(const uint8_t *b) { return (uint16_t)(b[0] | ((uint16_t)b[1] << 8)); }

int16_t imu_fifo_half_to_q15(uint16_t half)
{
    const bool negative = half & 0x8000;
    const unsigned exponent = (half >> 10) & 0x1f;
    const uint32_t mantissa = half & 0x3ff;
    uint32_t magnitude;

    if (exponent == 0) {
        magnitude = 0; /* zero or subnormal (under 2^-14, two Q15 steps) */
    } else if (exponent >= 16) {
        magnitude = 32767; /* >= 2.0, infinity or NaN: saturate */
    } else {
        /* value = (1024 + mantissa) * 2^(exponent - 25), scaled by 32767. */
        const unsigned shift = 25 - exponent;
        const uint64_t scaled = (uint64_t)(1024 + mantissa) * 32767;
        magnitude = (uint32_t)((scaled + ((uint64_t)1 << (shift - 1))) >> shift);
        if (magnitude > 32767) magnitude = 32767;
    }
    return (int16_t)(negative ? -(int32_t)magnitude : (int32_t)magnitude);
}

void imu_fifo_parser_reset(struct imu_fifo_parser *p) { memset(p, 0, sizeof(*p)); }

unsigned imu_fifo_parse(struct imu_fifo_parser *p, const uint8_t *raw, unsigned words,
                        struct imu_fifo_sample *out, unsigned max)
{
    unsigned count = 0;
    /* Index and time slot of the last sample emitted in this call, so that a
     * quaternion of the same slot arriving afterwards can still update it. */
    int last = -1;
    uint8_t last_slot = 0;

    for (unsigned w = 0; w < words; w++, raw += IMU_FIFO_WORD_BYTES) {
        const uint8_t tag = raw[0] >> 3, slot = (raw[0] >> 1) & 3;

        if (tag == IMU_FIFO_TAG_TIMESTAMP) {
            const uint32_t ts = (uint32_t)le16(raw + 1) | ((uint32_t)le16(raw + 3) << 16);
            p->timestamp_ticks += (uint32_t)(ts - p->timestamp_previous);
            p->timestamp_previous = ts;
            continue;
        }
        if (tag == IMU_FIFO_TAG_GAME_ROTATION) {
            for (int i = 0; i < 3; i++) p->quat[i] = imu_fifo_half_to_q15(le16(raw + 1 + 2 * i));
            if (last >= 0 && slot == last_slot) memcpy(out[last].quat, p->quat, sizeof(p->quat));
            continue;
        }
        if (tag != IMU_FIFO_TAG_GYRO && tag != IMU_FIFO_TAG_ACCEL) continue;

        /* A new time slot discards a half-built sample from the previous one. */
        if ((p->accel || p->gyro) && slot != p->slot) p->accel = p->gyro = false;
        p->slot = slot;
        int16_t *dst = tag == IMU_FIFO_TAG_GYRO ? p->cur.gyro : p->cur.accel;
        for (int i = 0; i < 3; i++) dst[i] = (int16_t)le16(raw + 1 + 2 * i);
        if (tag == IMU_FIFO_TAG_GYRO) p->gyro = true;
        else p->accel = true;

        if (p->accel && p->gyro) {
            p->accel = p->gyro = false;
            if (count >= max) { p->dropped++; continue; }
            memcpy(p->cur.quat, p->quat, sizeof(p->quat));
            out[count] = p->cur;
            last = (int)count++;
            last_slot = slot;
        }
    }
    return count;
}
