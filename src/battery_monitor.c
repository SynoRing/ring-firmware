#include "battery_monitor.h"
#include "battery_soc.h"
#include "battery_warning.h"
#include "pmic.h"
#include <zephyr/device.h>
#include <zephyr/drivers/adc.h>
#include <zephyr/dt-bindings/adc/nrf-saadc.h>
#include <zephyr/kernel.h>
#include <hal/nrf_saadc.h>
#include <errno.h>

static const struct device *const adc = DEVICE_DT_GET(DT_NODELABEL(adc));
/* Full scale has to cover VDD up to 3.6 V. The nRF54L SAADC has no 1/6 gain,
 * so it is 0.9 V reference x 4; SoCs that have that gain use 0.6 V x 6. */
static const struct adc_channel_cfg channel = {
#if NRF_SAADC_HAS_GAIN_1_6
    .gain = ADC_GAIN_1_6,
#else
    .gain = ADC_GAIN_1_4,
#endif
    .reference = ADC_REF_INTERNAL,
    .acquisition_time = ADC_ACQ_TIME(ADC_ACQ_TIME_MICROSECONDS, 40),
    .channel_id = 0,
    .input_positive = NRF_SAADC_VDD,
};
static bool adc_ready, calibrated;
static struct battery_warning warning;
static synoring_SupplyMonitor snapshot;
K_MUTEX_DEFINE(battery_lock);

/* State of charge: one PMIC sample every SOC_PERIOD_TICKS calls of the 1 Hz
 * tick. The first one is taken on the second call, i.e. in the main loop and
 * not in the boot-time call, because it sleeps 550 ms on the charger. */
#define SOC_PERIOD_TICKS 10
#define SOC_MAX_MISSES 6 /* a minute without a reading: the estimate is stale */
static struct battery_soc soc;
static uint32_t soc_ticks;
static uint8_t soc_misses;
static uint8_t soc_pct; /* 0 = no estimate; otherwise 1..100 */

static void soc_tick(void)
{
    if (soc_ticks++ % SOC_PERIOD_TICKS != 1) return;
    struct pmic_battery b;
    int rc = pmic_read_battery(&b);
    if (rc == -ENOTSUP) return; /* PMIC without an ADC: no cell measurement */
    if (rc) {
        if (soc_misses < SOC_MAX_MISSES && ++soc_misses == SOC_MAX_MISSES) {
            soc.valid = false;
            k_mutex_lock(&battery_lock, K_FOREVER);
            soc_pct = 0;
            k_mutex_unlock(&battery_lock);
            printk("[battery] no PMIC reading (rc=%d): percent unavailable\n", rc);
        }
        return;
    }
    soc_misses = 0;
    bool first = !soc.valid;
    uint8_t before = soc.pct;
    struct battery_soc_sample sample = {
        .vbat_mv = b.vbat_mv, .ichg_ua = b.ichg_ua,
        .vin_present = b.vin_present, .charge_done = b.charge_done,
    };
    battery_soc_update(&soc, &sample);
    k_mutex_lock(&battery_lock, K_FOREVER);
    /* 0 on the wire means "unavailable", so an empty cell reports 1. */
    soc_pct = soc.pct ? soc.pct : 1;
    k_mutex_unlock(&battery_lock);
    if (first || soc.pct != before)
        printk("[battery] %u%%: VBAT %u mV, charge %u uA, VIN=%d done=%d\n",
               soc.pct, b.vbat_mv, (unsigned)b.ichg_ua, b.vin_present, b.charge_done);
}

int battery_monitor_init(void)
{
    int rc = device_is_ready(adc) ? adc_channel_setup(adc, &channel) : -ENODEV;
    adc_ready = rc == 0;
    printk("[battery] VDD monitor init=%d; warn < %d mV x3, recover >= %d mV x5\n",
           rc, BATTERY_WARN_MV, BATTERY_RECOVER_MV);
    return rc;
}

void battery_monitor_tick(void)
{
    struct battery_observation v = {0};
    int16_t raw = 0;
    struct adc_sequence seq = {
        .channels = BIT(0), .buffer = &raw, .buffer_size = sizeof(raw),
        .resolution = 12, .oversampling = 4, .calibrate = !calibrated,
    };
    if (adc_ready && !adc_read(adc, &seq)) {
        calibrated = true;
        int32_t mv = raw;
        if (!adc_raw_to_millivolts(adc_ref_internal(adc), channel.gain, 12, &mv) &&
            mv >= 1700 && mv <= 3600) {
            v.supply_valid = true;
            v.supply_mv = mv;
        }
    }
    v.pmic_valid = !pmic_read_supply_state(&v.vin_present, &v.pmic_uvlo);
    bool was_low = warning.low;
    battery_warning_update(&warning, &v);
    k_mutex_lock(&battery_lock, K_FOREVER);
    snapshot = (synoring_SupplyMonitor){
        .supply_mv = v.supply_mv, .supply_valid = v.supply_valid,
        .pmic_valid = v.pmic_valid, .pmic_uvlo = v.pmic_uvlo,
        .low = warning.low, .warning_sources = warning.sources,
    };
    k_mutex_unlock(&battery_lock);
    if (was_low != warning.low)
        printk("[battery] %s: VDD=%u mV valid=%d PMIC valid=%d UVLO=%d sources=%u\n",
               warning.low ? "LOW - recharge" : "warning cleared",
               v.supply_mv, v.supply_valid, v.pmic_valid, v.pmic_uvlo, warning.sources);
    soc_tick();
}

uint32_t battery_monitor_percent(void)
{
    k_mutex_lock(&battery_lock, K_FOREVER);
    uint32_t pct = soc_pct;
    k_mutex_unlock(&battery_lock);
    return pct;
}

int battery_monitor_sample_mv(void)
{
    if (!adc_ready) return -ENODEV;
    int16_t raw = 0;
    struct adc_sequence seq = {
        .channels = BIT(0), .buffer = &raw, .buffer_size = sizeof(raw),
        .resolution = 12, .oversampling = 0, .calibrate = false,
    };
    int rc = adc_read(adc, &seq);
    if (rc) return rc;
    int32_t mv = raw;
    rc = adc_raw_to_millivolts(adc_ref_internal(adc), channel.gain, 12, &mv);
    return rc ? rc : (int)mv;
}

void battery_monitor_fill(synoring_SupplyMonitor *out)
{
    k_mutex_lock(&battery_lock, K_FOREVER);
    *out = snapshot;
    k_mutex_unlock(&battery_lock);
}
