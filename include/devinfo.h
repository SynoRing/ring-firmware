#ifndef SYNORING_DEVINFO_H_
#define SYNORING_DEVINFO_H_
#include "synoring.pb.h"
#include <stddef.h>
void devinfo_serial(char *out, size_t size);
void devinfo_sensors(bool imu_present, bool touch_present, uint32_t touch_id);
void devinfo_build(synoring_DeviceInfo *info);
int devinfo_init(void);
void devinfo_check_saved_name(void);
int devinfo_set_name(const char *name);
size_t devinfo_read(uint8_t *buf, size_t size, size_t offset);
#endif
