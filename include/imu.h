#ifndef SYNORING_IMU_H_
#define SYNORING_IMU_H_

#include <stdint.h>
#include <stdbool.h>
#include "synoring.pb.h"

int imu_init(void);
void imu_read_sample(synoring_ImuSample *s);
int imu_set_config(uint32_t odr_hz, uint32_t accel_fs_g, uint32_t gyro_fs_dps);
uint32_t imu_get_odr(void);
uint32_t imu_get_accel_fs(void);
uint32_t imu_get_gyro_fs(void);

bool imu_config_valid(uint32_t odr, uint32_t afs, uint32_t gfs);
/* On-chip 6-axis orientation (game rotation vector). Takes effect at the next
 * imu_fifo_configure(). At 960 Hz the fusion block runs at 480 Hz, so the
 * batch size must be even. */
#define IMU_ORIENTATION_MAX_HZ 480
bool imu_orientation_valid(uint32_t odr, uint32_t batch, bool orientation);
void imu_set_orientation(bool enabled);
bool imu_get_orientation(void);
int imu_fifo_configure(bool enabled, uint32_t batch);
void imu_wait(void);
int imu_read_batch(synoring_ImuBatch *batch);
int imu_wake_on_motion(bool enabled);
bool imu_motion_pending(void);
/* True when the board wires a Qvar electrode; ImuSample.qvar then carries data. */
bool imu_has_qvar(void);

#endif /* SYNORING_IMU_H_ */
