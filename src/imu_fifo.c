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

void imu_fifo_parser_wait(struct imu_fifo_parser *p, bool qvar, bool rotation)
{
    p->wait_qvar = qvar;
    p->wait_rotation = rotation;
}

unsigned imu_fifo_qvar_words_per_sample(uint32_t odr_hz)
{
    if (!odr_hz || odr_hz > IMU_QVAR_ODR_HZ) return 4;
    return 2 + 2 * (IMU_QVAR_ODR_HZ / odr_hz);
}

unsigned imu_fifo_parse(struct imu_fifo_parser *p, const uint8_t *raw, unsigned words,
                        struct imu_fifo_sample *out, unsigned max)
{
    unsigned count = 0;
    /* Index of the current slot's sample if it was written in this call, so
     * that a quaternion or Qvar word arriving afterwards can still update it. */
    int last = -1;

    for (unsigned w = 0; w < words; w++, raw += IMU_FIFO_WORD_BYTES) {
        const uint8_t tag = raw[0] >> 3, slot = (raw[0] >> 1) & 3;
        bool write = false;

        if (tag == IMU_FIFO_TAG_TIMESTAMP) {
            const uint32_t ts = (uint32_t)le16(raw + 1) | ((uint32_t)le16(raw + 3) << 16);
            p->timestamp_ticks += (uint32_t)(ts - p->timestamp_previous);
            p->timestamp_previous = ts;
            continue;
        }
        if (tag != IMU_FIFO_TAG_GYRO && tag != IMU_FIFO_TAG_ACCEL &&
            tag != IMU_FIFO_TAG_GAME_ROTATION && tag != IMU_FIFO_TAG_QVAR) continue;

        if (slot != p->slot) {
            /* The previous time slot is over. A sample that was still waiting
             * for a word goes out with the most recent value; a half-built
             * one (gyro or accel missing) is discarded. */
            if (!p->emitted && p->accel && p->gyro) {
                if (count < max) {
                    memcpy(p->cur.quat, p->quat, sizeof(p->quat));
                    p->cur.qvar = p->qvar;
                    out[count++] = p->cur;
                } else {
                    p->dropped++;
                }
            }
            p->accel = p->gyro = p->rotation = p->qv = p->emitted = false;
            p->slot = slot;
            last = -1;
        }

        if (tag == IMU_FIFO_TAG_GAME_ROTATION) {
            for (int i = 0; i < 3; i++) p->quat[i] = imu_fifo_half_to_q15(le16(raw + 1 + 2 * i));
            p->rotation = true;
            if (last >= 0) memcpy(out[last].quat, p->quat, sizeof(p->quat));
        } else if (tag == IMU_FIFO_TAG_QVAR) {
            p->qvar = (int16_t)le16(raw + 1);
            p->qv = true;
            if (last >= 0) out[last].qvar = p->qvar;
        } else {
            int16_t *dst = tag == IMU_FIFO_TAG_GYRO ? p->cur.gyro : p->cur.accel;
            for (int i = 0; i < 3; i++) dst[i] = (int16_t)le16(raw + 1 + 2 * i);
            if (tag == IMU_FIFO_TAG_GYRO) p->gyro = true;
            else p->accel = true;
        }

        write = !p->emitted && p->accel && p->gyro && (!p->wait_qvar || p->qv) &&
                (!p->wait_rotation || p->rotation);
        if (write) {
            p->emitted = true;
            if (count >= max) { p->dropped++; continue; }
            memcpy(p->cur.quat, p->quat, sizeof(p->quat));
            p->cur.qvar = p->qvar;
            out[count] = p->cur;
            last = (int)count++;
        }
    }
    return count;
}
