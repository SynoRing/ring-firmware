#include "battery_soc.h"

/* 0.1C discharge curve, see battery_soc.h. 5 % steps, plus two extra points
 * on the steep tail below 5 %. */
static const struct {
    uint16_t mv;
    uint8_t pct;
} curve[] = {
    { 3000, 0 },  { 3300, 1 },  { 3500, 3 },  { 3610, 5 },  { 3668, 10 },
    { 3690, 15 }, { 3717, 20 }, { 3735, 25 }, { 3749, 30 }, { 3763, 35 },
    { 3779, 40 }, { 3799, 45 }, { 3822, 50 }, { 3850, 55 }, { 3885, 60 },
    { 3924, 65 }, { 3957, 70 }, { 4029, 75 }, { 4070, 80 }, { 4123, 85 },
    { 4178, 90 }, { 4238, 95 }, { 4342, 100 },
};
#define CURVE_POINTS (sizeof(curve) / sizeof(curve[0]))

uint8_t battery_soc_lookup(int32_t mv)
{
    if (mv <= curve[0].mv) return 0;
    for (unsigned int i = 1; i < CURVE_POINTS; i++) {
        if (mv < curve[i].mv) {
            int32_t span = curve[i].mv - curve[i - 1].mv;
            int32_t rise = curve[i].pct - curve[i - 1].pct;
            return (uint8_t)(curve[i - 1].pct +
                             ((mv - curve[i - 1].mv) * rise + span / 2) / span);
        }
    }
    return 100;
}

void battery_soc_update(struct battery_soc *s, const struct battery_soc_sample *in)
{
    bool first = !s->valid;
    /* Plugging or unplugging the charger steps the terminal voltage by I*R:
     * a filter still holding the old level would lag behind it. */
    if (first || s->vin_present != in->vin_present) {
        s->filt_mv = in->vbat_mv;
    } else {
        s->filt_mv = (uint16_t)((3U * s->filt_mv + in->vbat_mv + 2U) / 4U);
    }
    s->vin_present = in->vin_present;

    int32_t mv = s->filt_mv;
    uint8_t est;
    if (in->vin_present) {
        /* On the charger the system runs from VIN and the cell takes ichg,
         * instead of delivering the reference load. */
        mv -= (int32_t)((in->ichg_ua + BATTERY_SOC_REF_LOAD_UA) *
                        (uint64_t)BATTERY_SOC_R_MOHM / 1000000U);
        est = battery_soc_lookup(mv);
        if (in->charge_done || (in->ichg_ua < BATTERY_SOC_FULL_UA &&
                                s->filt_mv >= BATTERY_SOC_FULL_MV)) {
            est = 100;
        } else if (est > 99) {
            est = 99; /* 100 is reserved for "charging has finished" */
        }
    } else {
        est = battery_soc_lookup(mv);
    }

    if (first) {
        s->pct = est;
        s->valid = true;
        return;
    }
    int diff = (int)est - (int)s->pct;
    if (diff >= 2 || (diff == 1 && est == 100)) {
        s->pct++;
    } else if (diff <= -2 || (diff == -1 && est == 0)) {
        s->pct--;
    }
}
