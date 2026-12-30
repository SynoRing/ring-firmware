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
#define IMU_FIFO_TAG_QVAR 0x1f /* value in the first 16 bits, the rest zero */

/* The Qvar channel runs at a fixed rate (notch filter off). */
#define IMU_QVAR_ODR_HZ 240U

struct imu_fifo_sample {
    int16_t accel[3];
    int16_t gyro[3];
    /* x, y, z of the unit orientation quaternion, scale 1/32767. */
    int16_t quat[3];
    int16_t qvar; /* raw Qvar output */
};

struct imu_fifo_parser {
    struct imu_fifo_sample cur;
    /* Words seen in the current time slot, and whether its sample is out. */
    bool accel, gyro, rotation, qv, emitted;
    /* Hold a sample until its time slot has delivered these words. */
    bool wait_qvar, wait_rotation;
    uint8_t slot;
    /* Most recent quaternion; identity (0, 0, 0) until the first one arrives. */
    int16_t quat[3];
    int16_t qvar; /* most recent Qvar value */
    uint32_t timestamp_previous;
    uint64_t timestamp_ticks;
    unsigned dropped; /* samples discarded because the output was full */
};

void imu_fifo_parser_reset(struct imu_fifo_parser *p);

/*
 * By default a sample is written as soon as its time slot has delivered the
 * gyro and the accel word; that suits a caller that parses a whole watermark
 * in one call. A caller that stops reading at a full batch asks the parser to
 * wait for the Qvar and/or game-rotation word of the same slot instead, so
 * that the last sample of a read is complete too. A waiting sample whose word
 * never arrives is written on the first word of the next time slot.
 */
void imu_fifo_parser_wait(struct imu_fifo_parser *p, bool qvar, bool rotation);

/*
 * Consumes `words` FIFO words from `raw` and appends completed samples to
 * `out` (capacity `max`). State is kept across calls, so a time slot may
 * straddle two reads. A quaternion or Qvar word that arrives after its sample
 * was written still lands on that sample when both are in this call;
 * otherwise a sample carries the most recent value.
 * Returns the number of samples written.
 */
unsigned imu_fifo_parse(struct imu_fifo_parser *p, const uint8_t *raw, unsigned words,
                        struct imu_fifo_sample *out, unsigned max);

/* IEEE 754 half-precision value in [-1, 1] to Q15 (scale 1/32767), saturating. */
int16_t imu_fifo_half_to_q15(uint16_t half);

/*
 * FIFO words per accel+gyro sample while Qvar is batched, for rates up to
 * IMU_QVAR_ODR_HZ. The FIFO then gets a time slot every 1/240 s whatever the
 * IMU rate, each with a Qvar and a timestamp word, and the IMU slot adds gyro
 * and accel: 4, 6, 10, 18 words at 240, 120, 60, 30 Hz (measured on a ringv4
 * board; the datasheet does not say).
 */
unsigned imu_fifo_qvar_words_per_sample(uint32_t odr_hz);

#endif /* SYNORING_IMU_FIFO_H_ */
