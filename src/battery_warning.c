#include "battery_warning.h"

void battery_warning_update(struct battery_warning *s,
                            const struct battery_observation *v)
{
    bool external_power = v->pmic_valid && v->vin_present;
    if (!external_power && v->supply_valid && v->supply_mv < BATTERY_WARN_MV) {
        if (s->low_count < 3) ++s->low_count;
        if (s->low_count == 3) s->sources |= BATTERY_SOURCE_VDD;
    } else s->low_count = 0;

    /* Live STAT1 only: historical read-to-clear flags are not a present fault.
     * UVLO already has hardware filtering and may cut power immediately. */
    if (v->pmic_valid && !external_power && v->pmic_uvlo)
        s->sources |= BATTERY_SOURCE_PMIC;
    if (s->sources) s->low = true;

    /* Require positive evidence to clear a latched warning. Charger presence
     * can clear it even while a depleted cell is still below UVLO. */
    bool recovered = external_power ||
        (v->supply_valid && v->supply_mv >= BATTERY_RECOVER_MV &&
         v->pmic_valid && !v->pmic_uvlo);
    if (recovered) {
        if (s->recover_count < 5) ++s->recover_count;
        if (s->recover_count == 5) {
            s->low = false;
            s->sources = 0;
        }
    } else s->recover_count = 0;
}
