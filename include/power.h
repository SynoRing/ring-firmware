#ifndef SYNORING_POWER_H_
#define SYNORING_POWER_H_
#include "synoring.pb.h"
void power_boot_reason(uint32_t resetreas);
void power_init(void);
void power_tick(void);
void power_activity(void);
bool power_suspending(void);
void power_fill(synoring_PowerState *state);
int power_prepare(synoring_PowerAction action);
void power_execute_later(void);
int power_set_policy(const synoring_SetPowerPolicy *policy);
#endif
