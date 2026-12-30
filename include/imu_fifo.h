#ifndef SYNORING_IMU_FIFO_H_
#define SYNORING_IMU_FIFO_H_

#include <stdbool.h>
#include <stdint.h>

/*
 * Parser for the LSM6DSV16BX tagged FIFO stream. Pure C with no Zephyr or
 * protobuf dependency so tests/host can exercise it.
 *
 * A FIFO word is 7 bytes: TAG, then three little-endian 16-bit values.
 * TAG[7:3] is the sensor tag, TAG[2:1] a 2-bit time-slot counter shared by
 * every word batched in the same time slot.
 */
#define IMU_FIFO_WORD_BYTES 7
#define IMU_FIFO_MAX_SAMPLES 12

#define IMU_FIFO_TAG_GYRO 0x01
#define IMU_FIFO_TAG_ACCEL 0x02
#define IMU_FIFO_TAG_TIMESTAMP 0x04
#define IMU_FIFO_TAG_GAME_ROTATION 0x13

struct imu_fifo_sample {
    int16_t accel[3];
    int16_t gyro[3];
    /* x, y, z of the unit orientation quaternion, scale 1/32767. */
    int16_t quat[3];
};

struct imu_fifo_parser {
    struct imu_fifo_sample cur;
    bool accel, gyro;
    uint8_t slot;
    /* Most recent quaternion; identity (0, 0, 0) until the first one arrives. */
    int16_t quat[3];
    uint32_t timestamp_previous;
    uint64_t timestamp_ticks;
    unsigned dropped; /* samples discarded because the output was full */
};

void imu_fifo_parser_reset(struct imu_fifo_parser *p);

/*
 * Consumes `words` FIFO words from `raw` and appends completed samples to
 * `out` (capacity `max`). State is kept across calls, so a time slot may
 * straddle two reads. A quaternion that arrives after the accel/gyro words of
 * its own time slot still lands on that sample when both are in this call;
 * otherwise a sample carries the most recent quaternion.
 * Returns the number of samples written.
 */
unsigned imu_fifo_parse(struct imu_fifo_parser *p, const uint8_t *raw, unsigned words,
                        struct imu_fifo_sample *out, unsigned max);

/* IEEE 754 half-precision value in [-1, 1] to Q15 (scale 1/32767), saturating. */
int16_t imu_fifo_half_to_q15(uint16_t half);

#endif /* SYNORING_IMU_FIFO_H_ */
