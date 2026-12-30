#ifndef SYNORING_BLE_SERVICE_H_
#define SYNORING_BLE_SERVICE_H_

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

typedef void (*ble_command_cb_t)(const uint8_t *buf, uint16_t len, uint64_t received_us);

/* App-injected callback: serialize current DeviceStatus into buf, return length */
typedef uint16_t (*ble_status_fill_t)(uint8_t *buf, uint16_t bufsz);

int ble_service_init(void);
void ble_set_command_handler(ble_command_cb_t cb);
void ble_set_status_filler(ble_status_fill_t f);

int ble_notify_imu(const uint8_t *buf, uint16_t len);
int ble_notify_event(const uint8_t *buf, uint16_t len);
int ble_notify_status(const uint8_t *buf, uint16_t len);
/* `sent`, when given, runs once the frame has left the radio. It does not run
 * for a frame the stack drops (error, disconnect). */
int ble_notify_touch(const uint8_t *buf, uint16_t len, void (*sent)(void));

bool ble_imu_subscribed(void);
bool ble_touch_subscribed(void);
uint16_t ble_max_payload(void);

bool ble_connected(void);
void ble_link(uint32_t *interval_us, uint32_t *latency, uint32_t *phy);
int ble_request_link(uint16_t min, uint16_t max, uint16_t latency, uint8_t phy);

#endif /* SYNORING_BLE_SERVICE_H_ */
