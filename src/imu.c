#include "imu.h"
#include "imu_fifo.h"
#include "devclock.h"
#include "devlog.h"
#include <zephyr/drivers/gpio.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/printk.h>
#include <zephyr/device.h>
#include <zephyr/drivers/i2c.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/util.h>
#include <errno.h>

/*
 * LSM6DSV16BX driver module.
 * Register macros and read logic ported verbatim from the validated main.c
 * bring-up code.  Note the BX-variant accel output order is Z,Y,X.
 */

/* ---- LSM6DSV16BX registers ---- */
#define IMU_NODE	DT_NODELABEL(imu)
#define LSM_ADDR	DT_REG_ADDR(IMU_NODE)
#define REG_WHO_AM_I	0x0F
#define WHO_AM_I_VAL	0x71
#define REG_CTRL1	0x10  /* accel ODR / op-mode */
#define REG_CTRL2	0x11  /* gyro  ODR / op-mode */
#define REG_CTRL3	0x12  /* SW_RESET / IF_INC / BDU */
#define REG_CTRL6	0x15  /* gyro full-scale */
#define REG_CTRL7	0x16  /* Qvar enable / input impedance / pins */
#define REG_COUNTER_BDR1 0x0B  /* AH_QVAR_BATCH_EN */
#define REG_CTRL8	0x17  /* accel full-scale */
#define REG_OUTX_L_G	0x22  /* gyro  X,Y,Z */
#define REG_OUTZ_L_A	0x28  /* accel Z,Y,X (BX order!) */

#define CTRL3_BDU	BIT(6)
#define CTRL3_IF_INC	BIT(2)
#define CTRL3_SW_RESET	BIT(0)
#define OPMODE_HP	(0x0 << 4)

/* Qvar (DS13771 Rev 4 section 6.6 and CTRL7, p.36/p.63). `qvar-pins` in the
 * devicetree names the pins that carry an electrode: bit 0 = AH1/QVAR1
 * (pin 6), bit 1 = AH2/QVAR2 (pin 9). Zero (the default) leaves Qvar off,
 * which is what boards with both pins strapped need. Input impedance stays
 * at the 2.4 GOhm reset value; no notch or high-pass filter, so the channel
 * runs at 240 Hz with the full 0..318 Hz band (Table 21). */
#define QVAR_PINS	DT_PROP_OR(IMU_NODE, qvar_pins, 0)
#define QVAR_PRESENT	(QVAR_PINS != 0)
#define CTRL7_AH_QVAR_EN	BIT(7)
#define CTRL7_AH_QVAR1_EN	BIT(3)
#define CTRL7_AH_QVAR2_EN	BIT(2)
#define CTRL7_QVAR	(CTRL7_AH_QVAR_EN | ((QVAR_PINS & 1) ? CTRL7_AH_QVAR1_EN : 0) | \
			 ((QVAR_PINS & 2) ? CTRL7_AH_QVAR2_EN : 0))
#define BDR1_AH_QVAR_BATCH_EN	BIT(2)

/* The IMU has a TWIM to itself on every board; bus, address and INT1 pin come
 * from the devicetree `imu` node. */
static const struct device *const i2c_dev = DEVICE_DT_GET(DT_BUS(IMU_NODE));

/* Current configuration. Defaults: 120 Hz, 4 g, 2000 dps. */
static uint32_t cur_odr = 120;
static uint32_t cur_afs = 4;
static uint32_t cur_gfs = 2000;

/* ---- helpers: value to register bit field ---- */

/* Returns 0xFF for unsupported values */
static uint8_t odr_to_bits(uint32_t hz)
{
	switch (hz) {
	case 30:   return 0x04;
	case 60:   return 0x05;
	case 120:  return 0x06;
	case 240:  return 0x07;
	case 480:  return 0x08;
	case 960:  return 0x09;
	default:   return 0xFF;
	}
}

static uint8_t afs_to_bits(uint32_t g)
{
	switch (g) {
	case 2:    return 0x00;
	case 4:    return 0x01;
	case 8:    return 0x02;
	case 16:   return 0x03;
	default:   return 0xFF;
	}
}

static uint8_t gfs_to_bits(uint32_t dps)
{
	switch (dps) {
	case 250:  return 0x01;
	case 500:  return 0x02;
	case 1000: return 0x03;
	case 2000: return 0x04;
	default:   return 0xFF;
	}
}

/* ---- low-level I2C write ---- */
static int lsm_wr(uint8_t reg, uint8_t val)
{
	return i2c_reg_write_byte(i2c_dev, LSM_ADDR, reg, val);
}

static const struct gpio_dt_spec irq_pin = GPIO_DT_SPEC_GET(IMU_NODE, irq_gpios);
static struct gpio_callback irq_cb;
static K_SEM_DEFINE(fifo_sem, 0, 1);
static struct k_spinlock irq_lock;
static uint64_t irq_us;
static bool fifo_enabled, boundary = true;
static uint32_t fifo_batch = 2;
static double period_us, next_us;
static uint64_t previous_anchor;
static uint64_t measured_samples;
static uint64_t measured_anchor;
static int8_t freq_fine;
static bool motion_mode;

/* ---- FIFO layout ----
 * Every time slot batches accel + gyro + timestamp. With orientation enabled
 * the sensor-fusion block (SFLP) adds one game-rotation word per slot, at the
 * IMU rate up to 480 Hz; at 960 Hz it runs at 480 Hz, one word every other
 * slot, so a batch must then hold an even number of samples. */
#define SFLP_MAX_HZ 480
/* Up to 240 Hz the FIFO is drained one word per I2C transaction, as before.
 * Faster rates need a single burst: the device wraps the read address from
 * FIFO_DATA_OUT_Z_H back to FIFO_DATA_OUT_TAG, so one read returns whole
 * 7-byte words back to back. */
#define FIFO_BURST_ABOVE_HZ 240
#define FIFO_MAX_WORDS (IMU_FIFO_MAX_SAMPLES * 3) /* see imu_fifo_configure() */
static bool want_orientation, fifo_orientation;
static uint32_t fifo_words;      /* tagged words per batch == watermark */
static uint32_t fifo_slot_words; /* tagged words per sample period, rounded up */
/* With Qvar batched the FIFO is read one word at a time until the batch is
 * full, instead of one watermark of words per call: see imu_fifo_configure(). */
static bool fifo_qvar;
static bool qvar_on;      /* AH_QVAR_EN is set in the chip */
static bool fifo_rate_logged;
static uint32_t fifo_words_read, fifo_words_mark;
/* Below 240 Hz the FIFO also holds Qvar slots without an IMU sample, so the
 * first watermark after a start can fall between two IMU samples. Reading up
 * to the last whole sample leaves exactly the words that make every later
 * watermark land on an IMU slot, so that first batch only locks the phase:
 * its interrupt time must not seed the sample clock. */
static bool phase_lock_pending;
static struct imu_fifo_parser parser;
static uint8_t fifo_raw[FIFO_MAX_WORDS * IMU_FIFO_WORD_BYTES];
static struct imu_fifo_sample fifo_out[IMU_FIFO_MAX_SAMPLES];

/* Embedded-function registers live on a second page selected through
 * FUNC_CFG_ACCESS. Always switch back, also after an error: every other
 * register access in this driver assumes the main page. */
#define REG_FUNC_CFG_ACCESS	0x01
#define EMB_FUNC_REG_ACCESS	BIT(7)
#define EMB_FUNC_EN_A		0x04  /* SFLP_GAME_EN = bit 1 */
#define EMB_FUNC_FIFO_EN_A	0x44  /* SFLP_GAME_FIFO_EN = bit 1 */
#define EMB_SFLP_ODR		0x5e  /* SFLP_GAME_ODR = bits 5:3 */
static int emb_update(uint8_t reg, uint8_t mask, uint8_t value)
{
    uint8_t current;
    if (i2c_reg_read_byte(i2c_dev, LSM_ADDR, reg, &current)) return -EIO;
    return lsm_wr(reg, (current & ~mask) | (value & mask)) ? -EIO : 0;
}
static int sflp_configure(bool enabled)
{
    /* SFLP_GAME_ODR: 15 Hz = 0, doubling up to 480 Hz = 5. */
    uint8_t rate = 1;
    for (uint32_t hz = 30; hz < MIN(cur_odr, SFLP_MAX_HZ); hz *= 2) rate++;
    if (lsm_wr(REG_FUNC_CFG_ACCESS, EMB_FUNC_REG_ACCESS)) return -EIO;
    int rc = 0;
    if (enabled) rc = emb_update(EMB_SFLP_ODR, 0x38, rate << 3);
    if (!rc) rc = emb_update(EMB_FUNC_FIFO_EN_A, BIT(1), enabled ? BIT(1) : 0);
    if (!rc) rc = emb_update(EMB_FUNC_EN_A, BIT(1), enabled ? BIT(1) : 0);
    if (lsm_wr(REG_FUNC_CFG_ACCESS, 0)) return -EIO;
    return rc;
}

bool imu_has_qvar(void) { return QVAR_PRESENT; }

/* The Qvar chain may only be switched on while both sensors are powered
 * down (CTRL7 description), and it requires the accelerometer in
 * high-performance mode (section 6.6), so it is off outside streaming. */
static int qvar_set(bool on)
{
    if (!QVAR_PRESENT || on == qvar_on) return 0;
    if (lsm_wr(REG_CTRL1, 0) || lsm_wr(REG_CTRL2, 0) ||
        lsm_wr(REG_CTRL7, on ? CTRL7_QVAR : 0)) return -EIO;
    qvar_on = on;
    return 0;
}
static void fifo_isr(const struct device *port, struct gpio_callback *cb, uint32_t pins)
{
    ARG_UNUSED(port); ARG_UNUSED(cb); ARG_UNUSED(pins);
    uint64_t now = devclock_us();
    k_spinlock_key_t key = k_spin_lock(&irq_lock);
    irq_us = now;
    k_spin_unlock(&irq_lock, key);
    k_sem_give(&fifo_sem);
}
/* ---- public API ---- */

int imu_init(void)
{
	uint8_t who = 0;
	int rc;

	if (!device_is_ready(i2c_dev)) {
		printk("imu: i2c bus not ready\n");
		return -ENODEV;
	}

	rc = i2c_reg_read_byte(i2c_dev, LSM_ADDR, REG_WHO_AM_I, &who);
	if (rc) {
		printk("WHO_AM_I read failed (rc=%d) -- IMU not answering on the bus\n", rc);
		return rc;
	}
	printk("WHO_AM_I = 0x%02x (expect 0x%02x) -> %s\n", who, WHO_AM_I_VAL,
	       (who == WHO_AM_I_VAL) ? "OK" : "MISMATCH");
	if (who != WHO_AM_I_VAL) {
		return -ENODEV;
	}

	/* soft reset, wait for self-clear */
	lsm_wr(REG_CTRL3, CTRL3_SW_RESET);
	uint8_t c3;
	int64_t t0 = k_uptime_get();

	do {
		if (k_uptime_get() - t0 > 50) {
			printk("soft-reset timeout\n");
			return -ETIMEDOUT;
		}
		if (i2c_reg_read_byte(i2c_dev, LSM_ADDR, REG_CTRL3, &c3)) {
			return -EIO;
		}
	} while (c3 & CTRL3_SW_RESET);

	/* global settings: BDU + auto-increment */
	lsm_wr(REG_CTRL3, CTRL3_BDU | CTRL3_IF_INC);
	qvar_on = false;	/* the reset cleared CTRL7 */

	/* apply cached config (defaults: 120 Hz / 4 g / 2000 dps) */
	uint8_t odr_bits = odr_to_bits(cur_odr);
	uint8_t afs_bits = afs_to_bits(cur_afs);
	uint8_t gfs_bits = gfs_to_bits(cur_gfs);

	lsm_wr(REG_CTRL1, OPMODE_HP | odr_bits);  /* accel ODR + HP mode */
	lsm_wr(REG_CTRL8, afs_bits);              /* accel full-scale */
	lsm_wr(REG_CTRL2, OPMODE_HP | odr_bits);  /* gyro ODR + HP mode */
	lsm_wr(REG_CTRL6, gfs_bits);              /* gyro full-scale */
	k_msleep(20);
    uint8_t fine;
    if (i2c_reg_read_byte(i2c_dev, LSM_ADDR, 0x4f, &fine)) return -EIO;
    freq_fine = (int8_t)fine;
    if (!gpio_is_ready_dt(&irq_pin)) return -ENODEV;
    rc = gpio_pin_configure_dt(&irq_pin, GPIO_INPUT);
    if (rc) return rc;
    gpio_init_callback(&irq_cb, fifo_isr, BIT(irq_pin.pin));
    rc = gpio_add_callback(irq_pin.port, &irq_cb);
    if (rc) return rc;
    return gpio_pin_interrupt_configure_dt(&irq_pin, GPIO_INT_EDGE_TO_ACTIVE);
}

void imu_read_sample(synoring_ImuSample *s)
{
	uint8_t b[6];
	int16_t ax, ay, az, gx, gy, gz;

	/* This is the public telemetry source: on any bus error, emit a defined
	 * zero sample rather than stack garbage so downstream (BLE) data is sane. */

	/* Accel: burst-read 6 bytes from REG_OUTZ_L_A; BX-variant order is Z,Y,X */
	if (i2c_burst_read(i2c_dev, LSM_ADDR, REG_OUTZ_L_A, b, 6)) {
		s->ax = s->ay = s->az = s->gx = s->gy = s->gz = 0;
		return;
	}
	az = (int16_t)((uint16_t)b[1] << 8 | b[0]);
	ay = (int16_t)((uint16_t)b[3] << 8 | b[2]);
	ax = (int16_t)((uint16_t)b[5] << 8 | b[4]);

	/* Gyro: burst-read 6 bytes from REG_OUTX_L_G; order is X,Y,Z */
	if (i2c_burst_read(i2c_dev, LSM_ADDR, REG_OUTX_L_G, b, 6)) {
		s->ax = s->ay = s->az = s->gx = s->gy = s->gz = 0;
		return;
	}
	gx = (int16_t)((uint16_t)b[1] << 8 | b[0]);
	gy = (int16_t)((uint16_t)b[3] << 8 | b[2]);
	gz = (int16_t)((uint16_t)b[5] << 8 | b[4]);

	s->ax = ax;
	s->ay = ay;
	s->az = az;
	s->gx = gx;
	s->gy = gy;
	s->gz = gz;
}

int imu_set_config(uint32_t odr_hz, uint32_t accel_fs_g, uint32_t gyro_fs_dps)
{
	uint8_t odr_bits = odr_to_bits(odr_hz);
	uint8_t afs_bits = afs_to_bits(accel_fs_g);
	uint8_t gfs_bits = gfs_to_bits(gyro_fs_dps);

	if (odr_bits == 0xFF || afs_bits == 0xFF || gfs_bits == 0xFF) {
		return -EINVAL;
	}

    if (lsm_wr(REG_CTRL1, OPMODE_HP | odr_bits) ||
        lsm_wr(REG_CTRL2, OPMODE_HP | odr_bits) ||
        lsm_wr(REG_CTRL8, afs_bits) || lsm_wr(REG_CTRL6, gfs_bits)) return -EIO;
    cur_odr = odr_hz; cur_afs = accel_fs_g; cur_gfs = gyro_fs_dps;
	return 0;
}

uint32_t imu_get_odr(void)
{
	return cur_odr;
}

uint32_t imu_get_accel_fs(void)
{
	return cur_afs;
}

uint32_t imu_get_gyro_fs(void)
{
	return cur_gfs;
}

bool imu_config_valid(uint32_t odr, uint32_t afs, uint32_t gfs)
{
    return odr_to_bits(odr) != 0xff && afs_to_bits(afs) != 0xff && gfs_to_bits(gfs) != 0xff;
}
bool imu_orientation_valid(uint32_t odr, uint32_t batch, bool orientation)
{
    return !orientation || odr <= SFLP_MAX_HZ || (batch & 1) == 0;
}
void imu_set_orientation(bool enabled) { want_orientation = enabled; }
bool imu_get_orientation(void) { return want_orientation; }
int imu_fifo_configure(bool enabled, uint32_t batch)
{
    if (batch < 1 || batch > IMU_FIFO_MAX_SAMPLES) return -EINVAL;
    if (enabled && !imu_orientation_valid(cur_odr, batch, want_orientation)) return -EINVAL;
    fifo_enabled = false;
    if (lsm_wr(0x0d, 0) || lsm_wr(0x0a, 0)) return -EIO;
    k_sem_reset(&fifo_sem);
    boundary = true; next_us = 0;
    previous_anchor = measured_samples = measured_anchor = 0;
    imu_fifo_parser_reset(&parser);
    /* The fusion block only runs while a stream wants it: it needs the gyro,
     * which is off in wake-on-motion mode, and it costs supply current. */
    const bool orientation = enabled && want_orientation;
    if ((orientation || fifo_orientation) && sflp_configure(orientation)) return -EIO;
    fifo_orientation = orientation;
    /* Qvar is batched up to its own rate. Above it the FIFO layout with Qvar
     * has not been measured, so the channel stays off and samples carry 0. */
    fifo_qvar = enabled && QVAR_PRESENT && cur_odr <= IMU_QVAR_ODR_HZ;
    if (fifo_qvar) {
        /* Read word by word until the batch is full: the parser then holds
         * each sample until the Qvar (and game-rotation) word of its time
         * slot is in, and the watermark only decides when to start reading. */
        imu_fifo_parser_wait(&parser, true, orientation);
        fifo_slot_words = imu_fifo_qvar_words_per_sample(cur_odr) + (orientation ? 1 : 0);
        fifo_batch = batch;
        fifo_words = batch * fifo_slot_words;
    } else {
        fifo_slot_words = orientation ? 4 : 3;
        /* One read takes a whole watermark of words and must never hold more
         * than IMU_FIFO_MAX_SAMPLES samples, also while the fusion words are
         * missing (before the block's first output). So with orientation the
         * watermark is capped at the word count of a full batch without them,
         * which shortens the batch: 9 samples, or 10 above the fusion rate. */
        const bool halved = cur_odr > SFLP_MAX_HZ;
        if (orientation) {
            while (batch * 3 + (halved ? batch / 2 : batch) > IMU_FIFO_MAX_SAMPLES * 3)
                batch -= halved ? 2 : 1;
        }
        fifo_batch = batch;
        fifo_words = batch * 3;
        if (orientation) fifo_words += halved ? batch / 2 : batch;
    }
    fifo_rate_logged = false;
    fifo_words_read = fifo_words_mark = 0;
    phase_lock_pending = fifo_qvar && cur_odr < IMU_QVAR_ODR_HZ;
    // ST AN5845 section 6.4: BX is 1/46080 s (21.7 us), not 25 us.
    period_us = 1e6 / (cur_odr * (1.0 + 0.0013 * freq_fine));
    if (!enabled) return imu_wake_on_motion(true);
    motion_mode = false;
    if (lsm_wr(0x5e, 0) || qvar_set(fifo_qvar) || lsm_wr(REG_CTRL1, odr_to_bits(cur_odr)) ||
        lsm_wr(REG_CTRL2, odr_to_bits(cur_odr))) return -EIO;
    uint8_t odr = odr_to_bits(cur_odr);
    // WTM counts tagged words: accel + gyro + timestamp (+ game rotation) per time slot,
    // plus the Qvar and timestamp words of one sample period when Qvar is batched.
    if (lsm_wr(0x50, 0x40) || lsm_wr(0x42, 0xaa) ||
        lsm_wr(0x07, fifo_words) || lsm_wr(0x08, 0) ||
        lsm_wr(REG_COUNTER_BDR1, fifo_qvar ? BDR1_AH_QVAR_BATCH_EN : 0) ||
        lsm_wr(0x09, odr | (odr << 4)) || lsm_wr(0x0d, BIT(3)) ||
        lsm_wr(0x0a, 0x46)) return -EIO;
    fifo_enabled = true;
    return 0;
}

void imu_wait(void) { k_sem_take(&fifo_sem, K_MSEC(100)); }
int imu_read_batch(synoring_ImuBatch *batch)
{
    if (!fifo_enabled) return -EAGAIN;
    uint8_t status[2];
    if (i2c_burst_read(i2c_dev, LSM_ADDR, 0x1b, status, 2)) return -EIO;
    unsigned words = status[0] | ((status[1] & 1) << 8);
    if (status[1] & BIT(6)) {
        (void)imu_fifo_configure(true, fifo_batch);
        return -EOVERFLOW;
    }
    if (words < fifo_words) return -EAGAIN;
    k_spinlock_key_t key = k_spin_lock(&irq_lock);
    uint64_t anchor = irq_us;
    k_spin_unlock(&irq_lock, key);
    *batch = (synoring_ImuBatch)synoring_ImuBatch_init_zero;
    unsigned count = 0;
    if (fifo_qvar) {
        // Stop at a full batch; the parser keeps a half-read time slot across
        // calls, so the words already taken out of the FIFO are never lost.
        for (unsigned w = 0; w < words && count < fifo_batch; w++) {
            uint8_t raw[IMU_FIFO_WORD_BYTES];
            // ST PID reads TAG + six bytes per transaction, not past address 0x7e.
            if (i2c_burst_read(i2c_dev, LSM_ADDR, 0x78, raw, sizeof(raw))) return -EIO;
            fifo_words_read++;
            count += imu_fifo_parse(&parser, raw, 1, fifo_out + count, fifo_batch - count);
        }
    } else {
        // One batch worth of words per call. The parser keeps its state across
        // calls, so a time slot that straddles two reads is not lost.
        if (cur_odr > FIFO_BURST_ABOVE_HZ) {
            if (i2c_burst_read(i2c_dev, LSM_ADDR, 0x78, fifo_raw, fifo_words * IMU_FIFO_WORD_BYTES))
                return -EIO;
        } else {
            for (unsigned w = 0; w < fifo_words; w++) {
                // ST PID reads TAG + six bytes per transaction, not past address 0x7e.
                if (i2c_burst_read(i2c_dev, LSM_ADDR, 0x78, fifo_raw + w * IMU_FIFO_WORD_BYTES,
                                   IMU_FIFO_WORD_BYTES)) return -EIO;
            }
        }
        fifo_words_read += fifo_words;
        count = imu_fifo_parse(&parser, fifo_raw, fifo_words, fifo_out, ARRAY_SIZE(fifo_out));
    }
    for (unsigned n = 0; n < count; n++) {
        const struct imu_fifo_sample *f = &fifo_out[n];
        batch->samples[n] = (synoring_ImuSample){
            .ax = f->accel[0], .ay = f->accel[1], .az = f->accel[2],
            .gx = f->gyro[0], .gy = f->gyro[1], .gz = f->gyro[2], .qvar = f->qvar};
        if (fifo_orientation) {
            for (int axis = 0; axis < 3; axis++)
                sys_put_le16((uint16_t)f->quat[axis], &batch->orientation.bytes[n * 6 + axis * 2]);
        }
    }
    batch->samples_count = count;
    batch->orientation.size = fifo_orientation ? count * 6 : 0;
    if (!batch->samples_count) return -EAGAIN;
    if (phase_lock_pending) { phase_lock_pending = false; return -EAGAIN; }
    batch->odr_hz = cur_odr;
    batch->stream_boundary = boundary;
    // Reanchor at boundaries; ISR service jitter must not become sample jitter.
    if (!next_us) next_us = anchor - (fifo_batch - 1) * period_us;
    // Discipline the calibrated IMU oscillator to the nRF crystal. Only use
    // fresh watermarks with no backlog; a late drain must not move old data
    // forward to the present. Slew the phase by at most 20 us per batch.
    if (anchor != previous_anchor && words <= fifo_words + fifo_slot_words) {
        double target = anchor - (fifo_batch - 1) * period_us;
        double error = target - next_us;
        next_us += MAX(-20.0, MIN(20.0, error * 0.1));
        if (!measured_anchor) {
            measured_anchor = anchor; measured_samples = 0;
            fifo_words_mark = fifo_words_read;
        }
        else if (anchor - measured_anchor >= 1000000 && measured_samples) {
            double measured = (double)(anchor - measured_anchor) / measured_samples;
            if (measured > period_us * .97 && measured < period_us * 1.03)
                period_us = period_us * .9 + measured * .1;
            // Once per stream start on Qvar boards: the watermark rests on a
            // measured words-per-sample figure, so report what the FIFO holds.
            if (fifo_qvar && !fifo_rate_logged) {
                fifo_rate_logged = true;
                (void)devlog("imu fifo %u words / %u samples, expect %u each",
                             (unsigned)(fifo_words_read - fifo_words_mark),
                             (unsigned)measured_samples, (unsigned)fifo_slot_words);
            }
            fifo_words_mark = fifo_words_read;
            measured_anchor = anchor; measured_samples = 0;
        }
        previous_anchor = anchor;
    }
    batch->sample_period_us = period_us;
    batch->t_dev_us = (uint64_t)(next_us + 0.5);
    next_us += batch->samples_count * period_us;
    measured_samples += batch->samples_count;
    boundary = false;
    return 0;
}

int imu_wake_on_motion(bool enabled)
{
    fifo_enabled = false; motion_mode = enabled;
    // AN5845: LP accel (2 averages), 30 Hz, gyro off; wake high-pass
    // threshold 2/64 full scale, latched interrupt routed to INT1.
    // Qvar must be off first: it needs the accelerometer in high performance.
    if (lsm_wr(0x0d, 0) || lsm_wr(0x0a, 0) || qvar_set(false) ||
        lsm_wr(REG_COUNTER_BDR1, 0) || lsm_wr(REG_CTRL2, 0) ||
        lsm_wr(REG_CTRL1, enabled ? 0x44 : 0) || lsm_wr(0x50, enabled ? 0x80 : 0) ||
        lsm_wr(0x56, 0x01) || lsm_wr(0x5b, 2) || lsm_wr(0x5c, 0) ||
        lsm_wr(0x5e, enabled ? BIT(5) : 0)) return -EIO;
    uint8_t clear;
    return i2c_reg_read_byte(i2c_dev, LSM_ADDR, 0x45, &clear);
}
bool imu_motion_pending(void)
{
    if (!motion_mode) return false;
    uint8_t src;
    if (i2c_reg_read_byte(i2c_dev, LSM_ADDR, 0x45, &src)) return false;
    return (src & BIT(3)) != 0;
}
