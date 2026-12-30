#ifndef SYNORING_STREAM_PROFILE_H_
#define SYNORING_STREAM_PROFILE_H_
#include "synoring.pb.h"
#include <zephyr/kernel.h>
struct stream_settings {
    synoring_StreamProfile profile;
    uint16_t batch, ci_min, ci_max, latency, buffer_ms, touch_ms;
    uint8_t phy;
    bool retry;
    uint16_t gate_dps;  /* motion gate threshold, 0 = off */
};
extern struct k_mutex stream_lock;
int stream_profile_init(void);
int stream_profile_apply(synoring_StreamProfile profile, const synoring_CustomProfile *custom, uint32_t req_id);
int stream_configure(uint32_t odr, uint32_t afs, uint32_t gfs, uint32_t batch, bool orientation);
int stream_start(bool enabled);
bool stream_running(void);
void stream_profile_status(synoring_DeviceStatus *s);
void stream_profile_subscriptions(bool any);
void stream_profile_connected(void);
void stream_profile_disconnected(void);
void stream_profile_link_updated(void);
uint32_t stream_touch_ms(void);
/* Motion gate threshold in dps (0 = off). Call with stream_lock held. */
uint32_t stream_gate_dps(void);
void stream_submit(const uint8_t *buf, size_t len);
void stream_drop(void);
#endif
