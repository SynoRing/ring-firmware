#ifndef SYNORING_PMIC_H_
#define SYNORING_PMIC_H_

#include <stdbool.h>
#include <stdint.h>

/*
 * TI BQ25155 charger / power-path PMIC. The driver only relies on registers
 * that the BQ21061 (no ADC) has as well, so it builds for either part; the
 * devicetree `pmic` node says which part is fitted and where.
 *
 * The system 3V0 rail is the PMIC LS/LDO output. It boots at the register
 * default 1.8V, so the whole board self-starts on 1.8V; pmic_init() must run
 * FIRST in main() and raise the rail to 3.0V before anything draws real
 * current (radio, IMU): 1.8V has almost no margin over the IMU's 1.71V floor.
 *
 * I2C: 7-bit address 0x6B, on the TWIM it shares with the CY8CMBR3108 touch
 * controller (0x37), see the board dts.
 */

/*
 * Configure the charger: raise LS/LDO to 3.0V, set VBATREG=4.35V (HV cell),
 * set fast-charge current to 10mA and termination to 0.6mA (6%), lower the
 * battery UVLO to 2.8V (radio/IMU peaks otherwise latch the BATFET off),
 * disable the unserviced I2C watchdog (preserving
 * temperature protection and the charge safety timer), and verify read-back.
 * Returns 0 on success (device answered and read-back matched), negative errno
 * otherwise. Safe to call once at boot. Battery-only I2C access requires
 * the PMIC /LP pin high; low-power mode retains the enabled LDO output but
 * disables I2C (BQ21061 datasheet 7.4.2; BQ25155 SLUSDO1B 9.4.2).
 */
int pmic_init(void);
void pmic_diagnostics_poll(void);
/* Thread context only. The same sleeping mutex covers diagnostic polls and
 * register writes/RMW, never a spinlock around I2C. */
void pmic_transaction_begin(void);
void pmic_transaction_end(void);

/* Deprecated estimate: cached valid VIN && !DONE; not measured charge current.
 * False also covers missing/stale evidence; use diagnostics for tri-state UI. */
bool pmic_is_charging(void);

/* True if a valid input source (USB/charger) is present on VIN. */
bool pmic_vin_present(void);

/* Cached PMIC termination report, NOT proof the battery is full. */
bool pmic_charge_done(void);
/* Copy STAT0/STAT1 from one fresh cached poll. Never accesses the PMIC bus. */
int pmic_read_supply_state(bool *vin_present, bool *battery_uvlo);
bool pmic_available(void);
bool pmic_hard_reset_on_battery(void);
int pmic_enter_ship(void);
int pmic_hw_reset(void);

/* Raw single-register read under the PMIC mutex. Diagnostics only: never
 * read the read-to-clear FLAG registers (0x03..0x06) through this; the
 * power_diagnostics owner must stay the sole RC reader. */
int pmic_read_reg(uint8_t reg, uint8_t *val);
/* Raw single-register write under the PMIC mutex. Bench diagnostics only
 * (e.g. PMID_MODE tests); production configuration stays in pmic_init(). */
int pmic_write_reg(uint8_t reg, uint8_t val);
/* LDOCTRL, CHARGERCTRL0, VBAT_CTRL as read before pmic_init() wrote anything
 * this boot (0xFF = read failed). Defaults here mean the PMIC itself
 * restarted (Ship Mode exit on VIN insertion), not just the MCU. */
void pmic_boot_regs_get(uint8_t out[3]);

/* Drive the PMIC /LP pin: true = Low Power mode (rail stays up, I2C and ADC
 * off, lowest battery drain), false = Active Battery mode, returning once I2C
 * is usable again. -ENOTSUP where /LP is not routed to the MCU (no lp-gpios
 * in the devicetree). Thread context only. */
int pmic_low_power(bool enable);
/* One battery-voltage conversion from the BQ25155 ADC; sleeps 40 ms on
 * battery, 300 ms with VIN present. -ENOTSUP on parts without an ADC. Thread
 * context only. */
int pmic_read_vbat_mv(uint16_t *mv);

struct pmic_battery {
    uint16_t vbat_mv;   /* cell terminal voltage */
    uint32_t ichg_ua;   /* charge current into the cell, 0 off the charger */
    bool vin_present;   /* STAT0 at the moment of the measurement */
    bool charge_done;
};
/* Cell voltage, charge current and charger state from one PMIC visit, for the
 * state-of-charge estimate. Sleeps 40 ms on battery; on the charger 550 ms
 * the first time (and after VIN returns), then not at all. -ENOTSUP on parts
 * without an ADC. Thread context only. */
int pmic_read_battery(struct pmic_battery *out);

/* NOTE: battery voltage / percent comes from the PMIC ADC only. The SAADC
 * samples the regulated VDD rail, not the cell (no VBAT divider is used), so
 * the firmware reads the cell through pmic_read_battery() and reports an
 * estimate, see battery_soc.h. On parts without an ADC battery_pct stays 0
 * (unavailable). battery_monitor also samples regulated VDD and live PMIC
 * UVLO for a best-effort late warning, which is not a battery voltage
 * measurement. */

#endif /* SYNORING_PMIC_H_ */
