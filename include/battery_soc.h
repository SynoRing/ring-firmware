#ifndef SYNORING_BATTERY_SOC_H_
#define SYNORING_BATTERY_SOC_H_
#include <stdbool.h>
#include <stdint.h>

/*
 * Cell state of charge estimated from the terminal voltage, which the
 * BQ25155 ADC measures. There is no coulomb counter, so this is an
 * estimate: good to a few percent at both ends of the curve, about +-10 % on
 * the 3.65-3.80 V plateau where 1 % is only ~4 mV (the ADC alone is +-0.4 %,
 * i.e. +-17 mV, SLUSDO1B p11) and the load is not measured.
 *
 * Reference curve: 0.1C (1.8 mA) discharge of the 18 mAh, 4.35 V cell,
 * 4342 -> 3000 mV, 20.6 mAh measured (battery tester log, 1C charge then
 * 0.1C discharge). 0 % is the
 * tester's 3.0 V cut-off.
 */

/* Discharge current of the reference curve. */
#define BATTERY_SOC_REF_LOAD_UA 1800
/* Terminal voltage shifts by I*R against that curve. From the same export:
 * (1C charge voltage - 0.1C discharge voltage) / 19.8 mA is 10.5..12.6 ohm
 * between 5 % and 85 %. */
#define BATTERY_SOC_R_MOHM 12000
/* On the charger, a cell this close to the regulation voltage (4.35 V) that
 * takes less than the termination current is treated as full without waiting
 * for CHARGE_DONE, which the charger cannot raise while its DPPM loop is
 * active (SLUSDO1B p20-21). Known limit: a missing or open cell looks the
 * same - the charger holds the empty BAT node at the regulation voltage with
 * no current - and reads 100. */
#define BATTERY_SOC_FULL_MV 4280
#define BATTERY_SOC_FULL_UA 600

struct battery_soc_sample {
    uint16_t vbat_mv; /* cell terminal voltage */
    uint32_t ichg_ua; /* charge current into the cell; ignored off the charger */
    bool vin_present;
    bool charge_done;
};

struct battery_soc {
    bool valid; /* pct holds an estimate */
    bool vin_present; /* supply state of the previous sample */
    uint16_t filt_mv; /* low-passed vbat_mv */
    uint8_t pct; /* 0..100 */
};

/* Reference curve: percent for a terminal voltage under the reference load. */
uint8_t battery_soc_lookup(int32_t mv);

/* Feed one sample (every ~10 s). The first sample sets pct directly; after
 * that pct follows the estimate by at most one point per sample and ignores
 * a one-point difference, so load steps and ADC noise do not make it jump. */
void battery_soc_update(struct battery_soc *state, const struct battery_soc_sample *sample);

#endif /* SYNORING_BATTERY_SOC_H_ */
