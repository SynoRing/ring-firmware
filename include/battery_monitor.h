#ifndef SYNORING_BATTERY_MONITOR_H_
#define SYNORING_BATTERY_MONITOR_H_
#include "synoring.pb.h"
int battery_monitor_init(void);
void battery_monitor_tick(void);
void battery_monitor_fill(synoring_SupplyMonitor *out);
/* Estimated cell charge, 1..100, or 0 while there is none: the first seconds
 * after boot, the PMIC not answering, or a PMIC without an ADC. See
 * battery_soc.h. */
uint32_t battery_monitor_percent(void);
/* One immediate, undebounced SAADC VDD conversion in mV (negative errno on
 * failure). For fast diagnostic traces; the 1 Hz warning logic is unaffected. */
int battery_monitor_sample_mv(void);
#endif
