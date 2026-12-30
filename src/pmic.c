#include "pmic.h"
#include "power_diagnostics.h"
#include "devclock.h"
#include <zephyr/kernel.h>
#include <zephyr/sys/printk.h>
#include <zephyr/device.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/i2c.h>
#include <errno.h>
#include <string.h>

/*
 * Driver for the BQ25155 on this board. Every register and bit used below
 * sits at the same address with the same meaning and reset value in the
 * BQ21061 (BQ21061 datasheet §7.5.1; BQ25155 SLUSDO1B p41-66), so the driver
 * also builds for that part. The BQ25155 adds a 16-bit ADC (0x40..0x58).
 * Which part, which bus and which pins (/LP) come from the devicetree `pmic`
 * node.
 */
#define PMIC_NODE		DT_NODELABEL(pmic)
#define PMIC_HAS_ADC		DT_NODE_HAS_COMPAT(PMIC_NODE, ti_bq25155)
#define PMIC_HAS_LP_GPIO	DT_NODE_HAS_PROP(PMIC_NODE, lp_gpios)
#define PMIC_PART		(PMIC_HAS_ADC ? "BQ25155" : "BQ21061")

/* 7-bit I2C address: 0x6B (8-bit 0xD6). */
#define BQ_ADDR			DT_REG_ADDR(PMIC_NODE)

/* Register map, common to both parts. "datasheet" section numbers in this
 * file are the BQ21061 datasheet's (§7.5.1 is the map); "SLUSDO1B pN" is the
 * BQ25155 datasheet. */
#define REG_VBAT_CTRL		0x12	/* battery regulation voltage */
#define REG_ICHG_CTRL		0x13	/* fast-charge current */
#define REG_PCHRGCTRL		0x14
#define PCHRGCTRL_ICHARGE_RANGE BIT(7)
#define REG_TERMCTRL		0x15
#define TERMCTRL_FIELDS_MASK	0x3F	/* ITERM[5:1], TERM_DISABLE[0] */
#define REG_CHARGERCTRL0	0x17
#define CHARGERCTRL0_WATCHDOG_DISABLE BIT(4)
#define REG_LDOCTRL		0x1D	/* LS/LDO enable + output voltage */
#define REG_STAT1		0x01
#define REG_STAT2		0x02
#define REG_FLAG0		0x03	/* FLAG0..3 are read-to-clear latched fault events */
#define REG_FLAG1		0x04
#define REG_FLAG2		0x05
#define REG_FLAG3		0x06
#define REG_BUVLO		0x16	/* battery UVLO + IBAT_OCP limit */
#define REG_ICCTRL0		0x35	/* EN_SHIP_MODE(b7) AUTOWAKE(b5:4) HW/SW_RESET(b1:0) */
#define REG_ICCTRL1		0x36	/* MR_LPRESS(b7:6) PG_MODE(b3:2) PMID_MODE(b1:0) */
#define REG_ICCTRL2		0x37	/* PMID_REG_CTRL(b7:5) CHARGER_DISABLE(b0) */
#define REG_STAT0		0x00	/* charger status (datasheet §7.5.1.1) */
#define STAT0_VIN_PGOOD		BIT(0)	/* input source present, VUVLO<VIN<VOVP */
#define STAT0_CHARGE_DONE	BIT(5)	/* charge cycle complete */
#define STAT0_CHRG_CV		BIT(6)	/* constant-voltage (taper) mode */

/* BQ25155 only: 16-bit ADC (SLUSDO1B p67-70, p89). */
#define REG_ADCCTRL0		0x40	/* READ_RATE(b7:6) CONV_START(b5) CONV_SPEED(b4:3) */
#define ADCCTRL0_READ_RATE_MASK	0xC0	/* 00 = manual read on battery */
#define ADCCTRL0_CONV_START	BIT(5)	/* self-clearing */
#define ADCCTRL0_CONV_SPEED_MASK 0x18	/* 00 = 24 ms, highest accuracy */
#define REG_ADC_DATA_VBAT_M	0x42	/* VBAT_ADC[15:8]; 0x43 holds [7:0] */
/* 0x44/0x45 TS, 0x46/0x47 ICHG: one burst from VBAT_M reaches all three (p41). */
#define REG_ADC_READ_EN		0x58
#define ADC_READ_EN_VBAT	BIT(3)
#define ADC_READ_EN_ICHG	BIT(5)

/*
 * Programmed values (see include/pmic.h for the rail-order rationale):
 *
 *  VBAT_CTRL 0x4B  VBATREG = 3.6V + code*10mV = 3.6 + 75*0.01 = 4.35V.
 *                  Charge voltage of the 18mAh 4.35V cell.
 *  ICHG_CTRL 0x08  Fast charge = code * 1.25mA = 10mA (~0.56C at 18mAh;
 *                  the cell allows 1C).
 *  TERMCTRL  0x0C  ITERM=6% of 10mA = 0.6mA (0.033C at 18mAh), enabled.
 *                  Bits 7:6 are preserved by read/modify/write.
 *  LDOCTRL   0xE0  EN=1, VLDO code = (3000-600)/100 = 24 (11000b) -> 3.0V.
 *                  Written on the fly; the LDO need not be disabled to change
 *                  its output voltage (datasheet §7.3.4).
 */
#define VAL_VBAT_CTRL		0x4B
#define VAL_ICHG_CTRL		0x08
#define VAL_TERMCTRL_FIELDS	(6U << 1)
#define VAL_LDOCTRL		0xE0
/*
 *  BUVLO[2:0] 0x3   Battery UVLO 2.8V (default 0x0 = 3.0V, 150mV hysteresis).
 *                  On battery only, VBAT < BUVLO opens the BATFET and the board
 *                  stays dead until VIN returns (datasheet 7.4.3). The 18mAh
 *                  cell sags hard under radio/IMU peaks, so give the transient
 *                  200mV more room; the LDO still needs ~3.1V in, so a deeper
 *                  setting would only trade a PMIC latch-off for an nRF brownout.
 *                  IBAT_OCP and VLOWV_SEL bits are preserved.
 */
#define BUVLO_FIELD_MASK	0x07
#define VAL_BUVLO_FIELD		0x03

/* PMIC bus = whatever the `pmic` node hangs off: on ringv4 the TWIM shared
 * with the CY8CMBR3108 touch controller, see the board dts. */
static const struct device *const bq_i2c = DEVICE_DT_GET(DT_BUS(PMIC_NODE));
#if PMIC_HAS_LP_GPIO
static const struct gpio_dt_spec lp_pin = GPIO_DT_SPEC_GET(PMIC_NODE, lp_gpios);
#endif
K_MUTEX_DEFINE(pmic_io_lock);
void pmic_transaction_begin(void) { k_mutex_lock(&pmic_io_lock, K_FOREVER); }
void pmic_transaction_end(void) { k_mutex_unlock(&pmic_io_lock); }

static int wr(uint8_t reg, uint8_t val)
{
	return i2c_reg_write_byte(bq_i2c, BQ_ADDR, reg, val);
}

static int rd(uint8_t reg, uint8_t *val)
{
	if (!device_is_ready(bq_i2c)) return -ENODEV;
	return i2c_reg_read_byte(bq_i2c, BQ_ADDR, reg, val);
}

static bool battery_i2c_verified;

int pmic_read_reg(uint8_t reg, uint8_t *val)
{
	pmic_transaction_begin();
	int rc = rd(reg, val);
	pmic_transaction_end();
	return rc;
}

int pmic_write_reg(uint8_t reg, uint8_t val)
{
	pmic_transaction_begin();
	int rc = wr(reg, val);
	pmic_transaction_end();
	return rc;
}

/* What the PMIC held before pmic_init() wrote anything this boot. After a
 * Ship Mode exit (VIN insertion) these sit at datasheet defaults (LDOCTRL
 * 0xB0, CHARGERCTRL0 0x82, VBAT_CTRL 0x3C); after a plain MCU reset they
 * still carry our values. With the I2C watchdog disabled this tells "the
 * PMIC restarted" from "only the nRF restarted". 0xFF = read failed. */
static const uint8_t boot_regs_addr[3] = { REG_LDOCTRL, REG_CHARGERCTRL0, REG_VBAT_CTRL };
static uint8_t boot_regs[3] = { 0xFF, 0xFF, 0xFF };
void pmic_boot_regs_get(uint8_t out[3])
{
	memcpy(out, boot_regs, sizeof(boot_regs));
}

int pmic_read_supply_state(bool *vin_present, bool *battery_uvlo)
{
    synoring_PowerDiagnostics d;
    power_diagnostics_get(&d);
    uint64_t now = devclock_us();
    if (!d.sample_seq || (d.register_valid_mask & 3) != 3 || now < d.t_dev_end_us ||
        now - d.t_dev_end_us > POWER_DIAG_FRESH_US) return -EIO;
    *vin_present = (d.raw_registers.bytes[0] & STAT0_VIN_PGOOD) != 0;
    *battery_uvlo = (d.raw_registers.bytes[1] & BIT(4)) != 0;
    return 0;
}

bool pmic_available(void)
{
    uint8_t s;
    return power_diagnostics_cached_register(0, &s);
}
bool pmic_hard_reset_on_battery(void)
{
    pmic_transaction_begin();
    bool verified = battery_i2c_verified;
    pmic_transaction_end();
    return verified;
}
int pmic_enter_ship(void)
{
    uint8_t ctrl;
    pmic_transaction_begin();
    int rc = pmic_vin_present() ? rd(REG_ICCTRL0, &ctrl) : -ENOTSUP;
    if (!rc) rc = wr(REG_ICCTRL0, ctrl | BIT(7));
    pmic_transaction_end();
    return rc;
}
int pmic_hw_reset(void)
{
    uint8_t ctrl;
    pmic_transaction_begin();
    int rc = rd(REG_ICCTRL0, &ctrl);
    if (!rc) rc = wr(REG_ICCTRL0, ctrl | BIT(1));
    pmic_transaction_end();
    return rc;
}

/*
 * /LP handling (BQ25155 SLUSDO1B p6, Table 9-7 p37, §9.4.2 p38). The pin has
 * an internal pull-down, so on battery the PMIC sits in Low Power mode until
 * the MCU drives /LP high: the LS/LDO keeps the state it had, but I2C and the
 * ADC are off. tLP_EXIT_I2C is 1 ms max (p13). /LP is ignored while VIN is
 * present.
 */
int pmic_low_power(bool enable)
{
#if PMIC_HAS_LP_GPIO
    if (!gpio_is_ready_dt(&lp_pin)) return -ENODEV;
    pmic_transaction_begin();
    /* lp-gpios is ACTIVE_LOW: logical 1 = pin low = Low Power mode. */
    int rc = gpio_pin_configure_dt(&lp_pin, enable ? GPIO_OUTPUT_ACTIVE : GPIO_OUTPUT_INACTIVE);
    if (!rc && !enable) k_msleep(2);
    pmic_transaction_end();
    return rc;
#else
    ARG_UNUSED(enable);
    return -ENOTSUP;
#endif
}

int pmic_read_vbat_mv(uint16_t *mv)
{
#if PMIC_HAS_ADC
    uint8_t stat0, ctrl, raw[2];
    pmic_transaction_begin();
    int rc = rd(REG_STAT0, &stat0);
    if (!rc) rc = wr(REG_ADC_READ_EN, ADC_READ_EN_VBAT);
    /* With VIN present the ADC free-runs, each channel about every 250 ms
     * (p23). On battery a conversion has to be requested (manual read rate)
     * and takes 24 ms at the default speed (p67). ADC_READY lives in the
     * read-to-clear FLAG0 owned by power_diagnostics, so wait instead of
     * polling it. */
    bool vin = !rc && (stat0 & STAT0_VIN_PGOOD);
    if (!rc && !vin) {
        rc = rd(REG_ADCCTRL0, &ctrl);
        ctrl &= ~(ADCCTRL0_READ_RATE_MASK | ADCCTRL0_CONV_SPEED_MASK);
        if (!rc) rc = wr(REG_ADCCTRL0, ctrl | ADCCTRL0_CONV_START);
    }
    pmic_transaction_end();
    if (rc) return rc;
    k_msleep(vin ? 300 : 40);
    pmic_transaction_begin();
    rc = i2c_burst_read(bq_i2c, BQ_ADDR, REG_ADC_DATA_VBAT_M, raw, sizeof(raw));
    pmic_transaction_end();
    if (rc) return rc;
    /* VBAT = code / 2^16 * 6 V (p24). */
    *mv = (uint16_t)((((uint32_t)raw[0] << 8 | raw[1]) * 6000U) >> 16);
    return 0;
#else
    ARG_UNUSED(mv);
    return -ENOTSUP;
#endif
}

int pmic_read_battery(struct pmic_battery *out)
{
#if PMIC_HAS_ADC
    uint8_t stat0, en, ctrl, raw[6];
    pmic_transaction_begin();
    int rc = rd(REG_STAT0, &stat0);
    bool vin = !rc && (stat0 & STAT0_VIN_PGOOD);
    /* Charge current only exists on the charger, and on battery every
     * enabled channel costs another 24 ms conversion. */
    uint8_t want = vin ? (ADC_READ_EN_VBAT | ADC_READ_EN_ICHG) : ADC_READ_EN_VBAT;
    if (!rc) rc = rd(REG_ADC_READ_EN, &en);
    /* With VIN present the enabled channels free-run, each about every
     * 250 ms (p23): once both are enabled their registers are never older
     * than that and there is nothing to wait for. */
    bool fresh = !rc && vin && (en & want) == want;
    if (!rc && en != want) rc = wr(REG_ADC_READ_EN, want);
    if (!rc && !vin) {
        rc = rd(REG_ADCCTRL0, &ctrl);
        ctrl &= ~(ADCCTRL0_READ_RATE_MASK | ADCCTRL0_CONV_SPEED_MASK);
        if (!rc) rc = wr(REG_ADCCTRL0, ctrl | ADCCTRL0_CONV_START);
    }
    pmic_transaction_end();
    if (rc) return rc;
    if (!vin) k_msleep(40);
    else if (!fresh) k_msleep(550);
    pmic_transaction_begin();
    rc = i2c_burst_read(bq_i2c, BQ_ADDR, REG_ADC_DATA_VBAT_M, raw, sizeof(raw));
    pmic_transaction_end();
    if (rc) return rc;
    /* VBAT = code / 2^16 * 6 V; ICHG = code / (0.8 * 2^16) of the programmed
     * fast-charge current (p24). In pre-charge (cell below VLOWV, 3.0 V by
     * default, p58) the reference is the pre-charge setting instead (p24),
     * so there this reads high. */
    out->vbat_mv = (uint16_t)((((uint32_t)raw[0] << 8 | raw[1]) * 6000U) >> 16);
    out->ichg_ua = vin ? ((uint32_t)raw[4] << 8 | raw[5]) * (VAL_ICHG_CTRL * 1250U) / 52429U : 0;
    out->vin_present = vin;
    out->charge_done = vin && (stat0 & STAT0_CHARGE_DONE);
    return 0;
#else
    ARG_UNUSED(out);
    return -ENOTSUP;
#endif
}

void pmic_diagnostics_poll(void)
{
    pmic_transaction_begin();
    power_diagnostics_capture_locked(rd);
    uint8_t s;
    if (power_diagnostics_cached_register(0, &s) && !(s & STAT0_VIN_PGOOD))
        battery_i2c_verified = true;
    pmic_transaction_end();
}

static int pmic_configure_locked(void)
{
	if (!device_is_ready(bq_i2c)) {
		printk("[pmic] i2c bus not ready\n");
		return -ENODEV;
	}

	/* Probe: the charger's VDD LDO is always-on, so it must ACK even on the
	 * 1.8V rail before we raise anything. */
	uint8_t v;
	int rc = rd(REG_LDOCTRL, &v);
	if (rc) {
		printk("[pmic] no ACK from %s @0x%02x (rc=%d)\n", PMIC_PART, BQ_ADDR, rc);
		return rc;
	}

	/* Defensive: pin the IC-control regs to their documented defaults so the
	 * battery path can never be parked in Ship Mode or PMID-disconnected.
	 * ICCTRL0 0x10: EN_SHIP_MODE=0, AUTOWAKE=1.2s.  ICCTRL1 0x00:
	 * PMID_MODE=00 (PMID from BAT, or VIN when present), MR long-press=HW reset. */
	rc = wr(REG_ICCTRL0, 0x10);
	if (rc) { printk("[pmic] ICCTRL0 write failed %d\n", rc); return rc; }
	rc = wr(REG_ICCTRL1, 0x00);
	if (rc) { printk("[pmic] ICCTRL1 write failed %d\n", rc); return rc; }

	/* Order matters: raise the system rail to 3.0V first so the rest of the
	 * board leaves the marginal 1.8V state as early as possible. */
	rc = wr(REG_LDOCTRL, VAL_LDOCTRL);
	if (rc) { printk("[pmic] LDOCTRL write failed %d\n", rc); return rc; }

	/* Preserve the established charger configuration. The default
	 * I2C watchdog expires after 25..50 s without a transaction and restores
	 * charger defaults. Disable that watchdog while preserving TS protection
	 * and the charge safety timer in the same register (datasheet 7.5.1.17).
	 * Do this before programming the battery-specific charge parameters. */
	uint8_t chargerctrl0;
	rc = rd(REG_CHARGERCTRL0, &chargerctrl0);
	if (rc) { printk("[pmic] CHARGERCTRL0 read failed %d\n", rc); return rc; }
	chargerctrl0 |= CHARGERCTRL0_WATCHDOG_DISABLE;
	rc = wr(REG_CHARGERCTRL0, chargerctrl0);
	if (rc) { printk("[pmic] CHARGERCTRL0 write failed %d\n", rc); return rc; }

	uint8_t buvlo;
	rc = rd(REG_BUVLO, &buvlo);
	if (rc) { printk("[pmic] BUVLO read failed %d\n", rc); return rc; }
	buvlo = (buvlo & ~BUVLO_FIELD_MASK) | VAL_BUVLO_FIELD;
	rc = wr(REG_BUVLO, buvlo);
	if (rc) { printk("[pmic] BUVLO write failed %d\n", rc); return rc; }

	rc = wr(REG_VBAT_CTRL, VAL_VBAT_CTRL);
	if (rc) { printk("[pmic] VBAT_CTRL write failed %d\n", rc); return rc; }

	/* Select 1.25mA steps explicitly; do not rely on a prior/default range.
	 * Preserve the pre-charge code and all other bits. */
	uint8_t pchrgctrl;
	rc = rd(REG_PCHRGCTRL, &pchrgctrl);
	if (rc) { printk("[pmic] PCHRGCTRL read failed %d\n", rc); return rc; }
	pchrgctrl &= ~PCHRGCTRL_ICHARGE_RANGE;
	rc = wr(REG_PCHRGCTRL, pchrgctrl);
	if (rc) { printk("[pmic] PCHRGCTRL write failed %d\n", rc); return rc; }

	rc = wr(REG_ICHG_CTRL, VAL_ICHG_CTRL);
	if (rc) { printk("[pmic] ICHG_CTRL write failed %d\n", rc); return rc; }

	/* Termination uses a fraction of fast-charge current, not battery C-rate.
	 * Explicitly select 6% and enable termination; preserve reserved bits. */
	uint8_t termctrl;
	rc = rd(REG_TERMCTRL, &termctrl);
	if (rc) { printk("[pmic] TERMCTRL read failed %d\n", rc); return rc; }
	termctrl = (termctrl & ~TERMCTRL_FIELDS_MASK) | VAL_TERMCTRL_FIELDS;
	rc = wr(REG_TERMCTRL, termctrl);
	if (rc) { printk("[pmic] TERMCTRL write failed %d\n", rc); return rc; }

	/* Confirm both the rail/charge settings and their watchdog protection. */
	uint8_t ldo = 0, vbat = 0, ichg = 0, ctrl0 = 0, pchg = 0, term = 0, uvlo = 0;
	if (rd(REG_LDOCTRL, &ldo) || rd(REG_VBAT_CTRL, &vbat) ||
	    rd(REG_ICHG_CTRL, &ichg) || rd(REG_CHARGERCTRL0, &ctrl0) ||
	    rd(REG_PCHRGCTRL, &pchg) || rd(REG_TERMCTRL, &term) || rd(REG_BUVLO, &uvlo)) {
		printk("[pmic] read-back failed\n");
		return -EIO;
	}
	printk("[pmic] LDOCTRL=0x%02x VBAT_CTRL=0x%02x ICHG_CTRL=0x%02x CHARGERCTRL0=0x%02x PCHRGCTRL=0x%02x TERMCTRL=0x%02x BUVLO=0x%02x\n",
	       ldo, vbat, ichg, ctrl0, pchg, term, uvlo);

	if (ldo != VAL_LDOCTRL || vbat != VAL_VBAT_CTRL ||
	    ichg != VAL_ICHG_CTRL || ctrl0 != chargerctrl0 || pchg != pchrgctrl ||
	    term != termctrl || uvlo != buvlo) {
		printk("[pmic] read-back mismatch (rail/charge settings not secured)\n");
		return -EIO;
	}
	printk("[pmic] OK: rail 3.0V, VBATREG 4.35V, Icharge 10mA, Iterm 0.6mA, BUVLO 2.8V\n");
	return 0;
}

int pmic_init(void)
{
    /* Leave Low Power mode first: on battery nothing below can reach the
     * PMIC while /LP is low, which is where a reset leaves the pin. */
    int lp = pmic_low_power(false);
    if (lp && lp != -ENOTSUP) printk("[pmic] /LP release failed %d\n", lp);
    pmic_transaction_begin();
    /* Sole RC reader captures before any initialization writes or dumps. */
    power_diagnostics_capture_locked(rd);
    power_diagnostics_dump("pre");
    for (unsigned i = 0; i < ARRAY_SIZE(boot_regs_addr); ++i) {
        if (rd(boot_regs_addr[i], &boot_regs[i])) boot_regs[i] = 0xFF;
    }
    printk("[pmic] boot regs LDOCTRL=0x%02x CHARGERCTRL0=0x%02x VBAT_CTRL=0x%02x\n",
           boot_regs[0], boot_regs[1], boot_regs[2]);
    int rc = pmic_configure_locked();
    if (!rc) power_diagnostics_configuration_verified_locked();
    power_diagnostics_capture_locked(rd);
    power_diagnostics_dump("post");
    pmic_transaction_end();
    return rc;
}

bool pmic_is_charging(void)
{
	uint8_t s;
	if (!power_diagnostics_cached_register(0, &s)) {
		return false;
	}
	/* Deprecated estimate only; /CE and actual charge current are unmeasured. */
	return (s & STAT0_VIN_PGOOD) && !(s & STAT0_CHARGE_DONE);
}

bool pmic_vin_present(void)
{
	uint8_t s;
	if (!power_diagnostics_cached_register(0, &s)) {
		return false;
	}
	return (s & STAT0_VIN_PGOOD) != 0;
}

bool pmic_charge_done(void)
{
	uint8_t s;
	if (!power_diagnostics_cached_register(0, &s)) {
		return false;
	}
	return (s & STAT0_CHARGE_DONE) != 0;
}
