#ifndef SYNORING_BATTERY_WARNING_H_
#define SYNORING_BATTERY_WARNING_H_
#include <stdbool.h>
#include <stdint.h>

/* These are SYSTEM RAIL thresholds, not cell voltage or a SoC curve. */
#define BATTERY_WARN_MV 2900
#define BATTERY_RECOVER_MV 2970
#define BATTERY_SOURCE_VDD 1u
#define BATTERY_SOURCE_PMIC 2u
struct battery_observation {
    uint16_t supply_mv;
    bool supply_valid, pmic_valid, vin_present, pmic_uvlo;
};
struct battery_warning {
    bool low;
    uint8_t sources, low_count, recover_count;
};
/* Call once per second. Invalid reads break confirmation, never imply zero V. */
void battery_warning_update(struct battery_warning *state,
                            const struct battery_observation *sample);
#endif
