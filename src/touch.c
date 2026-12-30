#include "touch.h"
#include "touch_tracker.h"
#include <zephyr/kernel.h>
#include <zephyr/sys/printk.h>
#include <zephyr/device.h>
#include <zephyr/drivers/i2c.h>
#include <zephyr/settings/settings.h>
#include <errno.h>
#include <string.h>

#define TOUCH_NODE		DT_NODELABEL(touch)
#define MBR3_ADDR		DT_REG_ADDR(TOUCH_NODE)
#define REG_SENSOR_EN		0x00
#define REG_CONFIG_CRC		0x7E	/* 2 bytes */
#define REG_CTRL_CMD		0x86
#define REG_CTRL_CMD_STATUS	0x88
#define REG_FAMILY_ID		0x8F
#define REG_DEVICE_ID		0x90	/* 2 bytes */
#define REG_BUTTON_STAT		0xAA	/* 2 bytes */
#define REG_DIFF_BASE		0xBA	/* SENSOR0..7, 2 bytes each (signed LE) */
#define CMD_SAVE_CHECK_CRC	0x02
#define TOUCH_SETTINGS_KEY "ring/touch/config_v1"
#define CMD_DEVICE_RESET	0xFF	/* CTRL_CMD: device resets itself (TRM 1.5.80) */

static struct touch_tracker tracker;
static struct touch_config applied_config = TOUCH_CONFIG_DEFAULT;
static bool config_known;
static struct k_spinlock config_lock;
static K_MUTEX_DEFINE(touch_io_lock);

/* Opt-in SWD/RTT measurement; zero in normal operation. See
 * tools/ringfw capture --touch-debug.
 * SENSOR_ID changes are asynchronous, so never block the touch path waiting
 * for them or mix these sequential samples into the live centroid blindly. */
volatile uint32_t touch_debug_enabled;
static bool debug_pending;
static uint8_t debug_index;
static uint32_t debug_requested_ms;

/* Bus and address come from the devicetree `touch` node (the bus is shared
 * with the PMIC). */
static const struct device *const i2c_dev = DEVICE_DT_GET(DT_BUS(TOUCH_NODE));

/* Config block, regs 0x00..0x7F ("TRM" below is the CY8CMBR3xxx registers
 * TRM).
 * SENSOR_EN=CS0,1,3,4,5,6 (0x00=0x7B). Per-sensor SENSITIVITY is the firmware
 * default 0.2pF/50cnt (sensitivity=1, 0x08=0x45, 0x09=0x15); valid saved
 * settings override this default at init. Button difference counts still cap
 * at 255; broad contact can saturate.
 * DEVICE_CFG2 (0x4F=0x49): SHIELD_EN=1 drives the shield electrode on the
 * CS7/SH pin to cancel back-side/table parasitic coupling that otherwise
 * showed up only on CS4; BUTTON_SLD_ARST=disabled so a held finger is not
 * recalibrated away after five seconds (TRM p91).
 * CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF, 0x00..0x7D) = 0xCD5D,
 * regenerated with configure_sensitivity(1) and checked by host tests.
 * SPO_CFG=0x24 explicitly enables SPO0=HI and SPO1=shield. With 0x10, HI is
 * disabled: polling works, but System OFF touch wake does not.
 * The CY8CMBR3108 has no hardware slider, so the firmware computes the
 * centroid from the raw DIFFERENCE_COUNT registers.
 * IMPORTANT: a saved config only takes effect after a DEVICE RESET (TRM); the
 * MBR3 runs off the always-on 3V0 rail and does not restart on nRF reset, so
 * touch_init() issues CTRL_CMD device reset to apply the config. */
static uint8_t mbr3_config[128] = {
	0x7B,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
	0x45,0x15,0x00,0x00,0x7F,0x7F,0x80,0x80,
	0x80,0x80,0x80,0x80,0x00,0x00,0x00,0x00,
	0x00,0x00,0x00,0x00,0x03,0x00,0x00,0x00,
	0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x80,
	0x05,0x00,0x00,0x02,0x00,0x02,0x00,0x00,
	0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
	0x00,0x00,0x00,0x00,0x00,0x00,0x01,0x01,
	0x00,0xFF,0xFF,0xFF,0xFF,0x00,0x00,0x00,
	0x00,0x00,0x00,0x00,0x24,0x03,0x01,0x49,
	0x00,0x37,0x06,0x00,0x00,0x0A,0x00,0x00,
	0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
	0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
	0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
	0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
	0x00,0x00,0x00,0x00,0x00,0x00,0x5D,0xCD,
};

/* burst-read offsets into the 16-byte DIFFERENCE_COUNT block (SENSORn at
 * offset n*2), in physical left->right order [CS1,CS6,CS5,CS4,CS0,CS3]
 * (electrode X positions along the strip). */
static const uint8_t diff_off[6] = { 2, 12, 10, 8, 0, 6 };

static uint16_t le16(const uint8_t *p)
{
	return (uint16_t)p[0] | ((uint16_t)p[1] << 8);
}

void touch_debug_sample(void)
{
	if (!touch_debug_enabled) { debug_pending = false; return; }
	if (k_mutex_lock(&touch_io_lock, K_NO_WAIT)) return;
	uint32_t now = k_uptime_get_32();
	uint8_t id = diff_off[debug_index] / 2;
	if (debug_pending) {
		/* 0xB9..0xE7: both normalized and debug reports, all three sync
		 * counters and echoed sensor ID in one transaction (TRM pp141-166). */
		uint8_t b[47];
		int rc = i2c_burst_read(i2c_dev, MBR3_ADDR, 0xB9, b, sizeof(b));
		if (!rc && b[35] == id && (b[0] & 15) == (b[34] & 15) &&
		    (b[34] & 15) == (b[46] & 15)) {
			printk("[traw] ms=%u cs=%u wait=%u norm=%u diff=%u base=%u raw=%u\n",
			       now, id, now - debug_requested_ms, le16(&b[1 + 2 * id]),
			       le16(&b[37]), le16(&b[39]), le16(&b[41]));
			debug_index = (debug_index + 1) % 6;
			debug_pending = false;
		} else if (now - debug_requested_ms >= 500) {
			printk("[traw] timeout cs=%u rc=%d\n", id, rc);
			debug_pending = false;
		}
	}
	if (!debug_pending) {
		id = diff_off[debug_index] / 2;
		if (!i2c_reg_write_byte(i2c_dev, MBR3_ADDR, 0x82, id)) {
			debug_requested_ms = k_uptime_get_32();
			debug_pending = true;
		}
	}
	k_mutex_unlock(&touch_io_lock);
}

static int rd16(uint8_t reg, uint16_t *val)
{
	uint8_t b[2];
	int rc = i2c_burst_read(i2c_dev, MBR3_ADDR, reg, b, 2);
	if (rc) {
		return rc;
	}
	*val = (uint16_t)b[0] | ((uint16_t)b[1] << 8);
	return 0;
}

/* Issue a device reset (CTRL_CMD=0xFF) and wait for the MBR3 to come back.
 * A saved config only takes effect after a reset, and the chip runs off the
 * always-on 3V0 rail (no power-cycle on nRF reset), so this is how a new or
 * freshly-loaded config is applied. Returns 0 once the chip answers again. */
static int mbr3_reset(void)
{
	/* The reset write may not be ACKed as the device drops off — ignore rc. */
	(void)i2c_reg_write_byte(i2c_dev, MBR3_ADDR, REG_CTRL_CMD, CMD_DEVICE_RESET);
	k_msleep(50);
	uint8_t fam;
	for (int i = 0; i < 24; i++) {	/* up to ~600 ms for reboot + retune */
		if (i2c_reg_read_byte(i2c_dev, MBR3_ADDR, REG_FAMILY_ID, &fam) == 0) {
			return 0;
		}
		k_msleep(25);
	}
	return -EIO;
}

static int provision(void)
{
	/* Write the full 128-byte config block in ONE contiguous I2C transaction
	 * [reg=0x00][128 bytes]. i2c_burst_write splits this into two messages,
	 * which the nRF TWIM driver must merge via a small concat buffer -> -ENOSPC
	 * for 129 bytes. A single i2c_write avoids that. */
	uint8_t wbuf[1 + sizeof(mbr3_config)];

	wbuf[0] = REG_SENSOR_EN;
	memcpy(&wbuf[1], mbr3_config, sizeof(mbr3_config));
	int rc = i2c_write(i2c_dev, wbuf, sizeof(wbuf), MBR3_ADDR);
	if (rc) {
		printk("touch: config write failed %d\n", rc);
		return rc;
	}
	rc = i2c_reg_write_byte(i2c_dev, MBR3_ADDR, REG_CTRL_CMD, CMD_SAVE_CHECK_CRC);
	if (rc) {
		printk("touch: SAVE cmd failed %d\n", rc);
		return rc;
	}
	/* poll CTRL_CMD back to 0 (done), with timeout */
	int64_t t0 = k_uptime_get();
	uint8_t cmd = CMD_SAVE_CHECK_CRC;
	do {
		if (k_uptime_get() - t0 > 500) {
			printk("touch: SAVE timeout\n");
			return -ETIMEDOUT;
		}
		k_msleep(20);
		/* The MBR3 NACKs I2C while saving its configuration to NVM.
		 * Retry within the existing deadline, keeping cmd unchanged until
		 * a read succeeds so a failed transaction cannot look like done. */
		uint8_t next_cmd;
		if (i2c_reg_read_byte(i2c_dev, MBR3_ADDR, REG_CTRL_CMD, &next_cmd)) {
			continue;
		}
		cmd = next_cmd;
	} while (cmd != 0);

	uint8_t status = 0xFF;
	rc = i2c_reg_read_byte(i2c_dev, MBR3_ADDR, REG_CTRL_CMD_STATUS, &status);
	if (rc) {
		printk("touch: status read failed %d\n", rc);
		return -EIO;
	}
	if (status != 0) {
		/* non-zero = CRC mismatch / NVM write error; surface it so we don't
		 * silently treat a failed save as success (and re-provision every boot) */
		printk("touch: provisioning failed, CTRL_CMD_STATUS=0x%02x\n", status);
		return -EIO;
	}
	/* Apply the just-saved config: it only takes effect after a device reset. */
	if (mbr3_reset()) {
		printk("touch: chip did not return after post-save reset\n");
		return -EIO;
	}
	printk("touch: provisioned OK + reset (CTRL_CMD_STATUS=0x%02x)\n", status);
	return 0;
}

static uint32_t device_id;
uint32_t touch_device_id(void) { return device_id; }

/* Explicit byte encoding: independent of struct layout and CPU endianness.
 * All five validated fields fit in one byte. Load directly, once before chip
 * initialization: BLE's later settings_load() must not reapply stale values. */
static int load_touch_config(const char *key, size_t len, settings_read_cb read_cb,
			     void *arg, void *param)
{
	ARG_UNUSED(param);
	if (key && key[0]) return 0;
	if (len != 5) {
		printk("touch: invalid saved config length, using defaults\n");
		return 0;
	}
	uint8_t data[5];
	ssize_t n = read_cb(arg, data, sizeof(data));
	if (n < 0) return (int)n;
	if (n != sizeof(data)) return -EIO;
	struct touch_config config = {data[0], data[1], data[2], data[3], data[4]};
	if (!touch_config_valid(&config)) {
		printk("touch: invalid saved config values, using defaults\n");
		return 0;
	}
	applied_config = config;
	printk("touch: restored %u/%u/%u/%u gain=%u\n", config.enter_threshold,
	       config.hold_threshold, config.noise_floor, config.release_ms, config.sensitivity);
	return 0;
}

static int save_touch_config(const struct touch_config *config)
{
	const uint8_t data[] = {config->enter_threshold, config->hold_threshold,
		config->noise_floor, config->release_ms, config->sensitivity};
	/* The settings store skips a write whose value is already stored, so
	 * repeated requests (including repeated defaults) cost no write endurance. */
	return settings_save_one(TOUCH_SETTINGS_KEY, data, sizeof(data));
}

static uint16_t configure_sensitivity(uint8_t s)
{
	/* CS0,1,3 in SENSITIVITY0; CS4,5,6 in SENSITIVITY1. */
	mbr3_config[8] = s | (s << 2) | (s << 6);
	mbr3_config[9] = s | (s << 2) | (s << 4);
	uint16_t crc = 0xFFFF;
	for (int i = 0; i < 126; i++) {
		crc ^= (uint16_t)mbr3_config[i] << 8;
		for (int bit = 0; bit < 8; bit++)
			crc = (crc & 0x8000) ? (crc << 1) ^ 0x1021 : crc << 1;
	}
	mbr3_config[126] = crc & 255;
	mbr3_config[127] = crc >> 8;
	return crc;
}

uint32_t touch_hw_threshold(void)
{
	/* FINGER_THRESHOLD0..7 (0x0C..0x13) of the enabled sensors. The MBR3
	 * raises HI when a sensor crosses its threshold; the highest one is the
	 * worst case for waking the firmware. */
	uint32_t worst = 0;
	for (int i = 0; i < 8; i++) {
		if ((mbr3_config[0x00] & BIT(i)) && mbr3_config[0x0C + i] > worst) {
			worst = mbr3_config[0x0C + i];
		}
	}
	return worst;
}

bool touch_get_config(struct touch_config *config)
{
	k_spinlock_key_t key = k_spin_lock(&config_lock);
	*config = applied_config;
	bool known = config_known;
	k_spin_unlock(&config_lock, key);
	return known;
}

int touch_set_config(const struct touch_config *config)
{
	if (!touch_config_valid(config)) return -ERANGE;
	k_mutex_lock(&touch_io_lock, K_FOREVER);
	int rc = 0;
	bool hardware_changed = config->sensitivity != applied_config.sensitivity || !config_known;
	uint8_t previous[128];
	memcpy(previous, mbr3_config, sizeof(previous));
	if (hardware_changed) {
		uint16_t crc = configure_sensitivity(config->sensitivity);
		rc = provision();
		uint16_t actual_crc = 0;
		if (!rc && (rd16(REG_CONFIG_CRC, &actual_crc) || actual_crc != crc)) rc = -EIO;
		if (!rc) k_msleep(1000); /* I2C-ready precedes SmartSense boot calibration. */
	}
	/* A successful command means durable as well as applied. On failure keep
	 * the old software settings and restore hardware if it was changed. */
	if (!rc) rc = save_touch_config(config);
	if (hardware_changed) {
		if (rc) {
			uint16_t actual_crc = 0;
			memcpy(mbr3_config, previous, sizeof(previous));
			bool restored = provision() == 0 && rd16(REG_CONFIG_CRC, &actual_crc) == 0 &&
				actual_crc == le16(&previous[126]);
			if (restored) k_msleep(1000);
			k_spinlock_key_t key = k_spin_lock(&config_lock);
			config_known = restored;
			k_spin_unlock(&config_lock, key);
		}
		memset(&tracker, 0, sizeof(tracker));
		debug_pending = false;
	}
	if (!rc) {
		k_spinlock_key_t key = k_spin_lock(&config_lock);
		applied_config = *config;
		config_known = true;
		k_spin_unlock(&config_lock, key);
	}
	k_mutex_unlock(&touch_io_lock);
	return rc;
}

int touch_init(void)
{
	memset(&tracker, 0, sizeof(tracker));
	config_known = false;
	applied_config = (struct touch_config)TOUCH_CONFIG_DEFAULT;
	int rc = settings_subsys_init();
	if (!rc) rc = settings_load_subtree_direct(TOUCH_SETTINGS_KEY, load_touch_config, NULL);
	if (rc) {
		printk("touch: settings load failed %d\n", rc);
		return rc;
	}
	uint16_t expected_crc = configure_sensitivity(applied_config.sensitivity);
	uint16_t dev_id = 0, crc = 0;
	uint8_t fam = 0;

	if (!device_is_ready(i2c_dev)) {
		printk("touch: i2c bus not ready\n");
		return -ENODEV;
	}

	/* Reset the MBR3 so it (re)loads its NVM config into operation. The chip is
	 * continuously powered by the 3V0 rail and does NOT restart when the nRF
	 * resets, so without this it keeps running whatever config was active at its
	 * last real power-up (stale) even after we save a new one. mbr3_reset()
	 * also waits out the reboot, doubling as the "chip alive" check. */
	if (mbr3_reset()) {
		printk("touch: no ACK from MBR3 @0x%02x after reset\n", MBR3_ADDR);
		return -EIO;
	}
	(void)i2c_reg_read_byte(i2c_dev, MBR3_ADDR, REG_FAMILY_ID, &fam);
	(void)rd16(REG_DEVICE_ID, &dev_id);	/* cosmetic: CRC read below catches bus errors */
	device_id = ((uint32_t)fam << 16) | dev_id;
	printk("touch: FAMILY_ID=0x%02x DEVICE_ID=0x%04x\n", fam, dev_id);

	if (rd16(REG_CONFIG_CRC, &crc)) {
		return -EIO;
	}
	if (crc == expected_crc) {
		config_known = true;
		printk("touch: already provisioned (CRC=0x%04x)\n", crc);
		return 0;
	}
	printk("touch: CRC=0x%04x != 0x%04x, provisioning...\n", crc, expected_crc);
	rc = provision();
	if (!rc && (rd16(REG_CONFIG_CRC, &crc) || crc != expected_crc)) rc = -EIO;
	config_known = rc == 0;
	return rc;
}

/* Debug helper (not called in normal builds): dump BUTTON_STAT and all eight
 * raw DIFFERENCE_COUNTs to the console. Call it from a loop over RTT when
 * tuning sensitivity / thresholds. Note the 4K RTT up-buffer wraps quickly,
 * so keep the call rate low if the boot log must survive. */
void touch_debug_dump(void)
{
	uint8_t b[16];
	uint16_t bstat = 0;
	(void)rd16(REG_BUTTON_STAT, &bstat);
	if (i2c_burst_read(i2c_dev, MBR3_ADDR, REG_DIFF_BASE, b, sizeof(b))) {
		printk("[tdbg] read failed\n");
		return;
	}
	int16_t d[8];
	for (int i = 0; i < 8; i++) {
		d[i] = (int16_t)((uint16_t)b[i * 2] | ((uint16_t)b[i * 2 + 1] << 8));
	}
	printk("[tdbg] BSTAT=0x%04x diff CS0..CS7: %d %d %d %d %d %d %d %d\n",
	       bstat, d[0], d[1], d[2], d[3], d[4], d[5], d[6], d[7]);
}

/* The MBR3 sleeps between scans and NACKs its address while asleep; the address
 * match wakes it and the host is expected to retry until it ACKs (CY8CMBR3xxx
 * datasheet, I2C communication guidelines). */
#define LP_I2C_TRIES	10
#define LP_I2C_RETRY_MS	5

static int lp_read(uint8_t reg, uint8_t *val, unsigned *retries)
{
    int rc = -EIO;
    for (int i = 0; i < LP_I2C_TRIES; i++) {
        rc = i2c_reg_read_byte(i2c_dev, MBR3_ADDR, reg, val);
        if (!rc) break;
        (*retries)++;
        k_msleep(LP_I2C_RETRY_MS);
    }
    return rc;
}

int touch_low_power(bool wake_on_touch)
{
    unsigned retries = 0;
    int rc = -EIO;
    if (wake_on_touch) {
        // Existing NVM config: REFRESH_CTRL=6 (120ms), STATE_TIMEOUT=10s.
        // It enters Look-for-Touch autonomously when the host stops polling.
        // CTRL_CMD=7 would stop scanning and BREAK touch wakeup (TRM 1.5.80).
        uint8_t refresh = 0, timeout = 0;
        rc = lp_read(0x52, &refresh, &retries);
        if (!rc) rc = lp_read(0x55, &timeout, &retries);
        if (retries) printk("[touch] low-power check: %u I2C retries, rc=%d\n", retries, rc);
        if (rc) return -EIO;
        return (refresh >= 1 && refresh <= 25 && timeout <= 63) ? 0 : -EINVAL;
    }
    for (int i = 0; i < LP_I2C_TRIES; i++) {
        rc = i2c_reg_write_byte(i2c_dev, MBR3_ADDR, REG_CTRL_CMD, 7);
        if (!rc) break;
        k_msleep(LP_I2C_RETRY_MS);
    }
    return rc;
}

int touch_read(bool *active, int32_t *position, int16_t sensors[6])
{
	/* Recalibration runs on a worker. Keep GATT status reads responsive and
	 * report no contact while the chip is being reset; never race its I2C. */
	if (k_mutex_lock(&touch_io_lock, K_NO_WAIT)) {
		*active = false; *position = -1; return -EBUSY;
	}
	uint8_t b[16];
	int rc = config_known ? i2c_burst_read(i2c_dev, MBR3_ADDR, REG_DIFF_BASE, b, sizeof(b)) : -EIO;
	if (rc) {
		touch_tracker_update_config(&tracker, sensors, false, k_uptime_get_32(), &applied_config);
		*active = tracker.active;
		*position = tracker.position;
		k_mutex_unlock(&touch_io_lock);
		return rc;
	}
	for (int i = 0; i < 6; i++) {
		uint8_t o = diff_off[i];
		int16_t s = (int16_t)((uint16_t)b[o] | ((uint16_t)b[o + 1] << 8));
		sensors[i] = s;
	}
	touch_tracker_update_config(&tracker, sensors, true, k_uptime_get_32(), &applied_config);
	*active = tracker.active;
	*position = tracker.position;
	k_mutex_unlock(&touch_io_lock);
	return 0;
}
