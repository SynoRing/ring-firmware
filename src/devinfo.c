#include "devinfo.h"
#include "imu.h"
#include "devclock.h"
#include "device_name.h"
#include "proto_io.h"
#include "pmic.h"
#include "imu.h"
#include <app_version.h>
#include <zephyr/kernel.h>
#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/settings/settings.h>
#include <stdio.h>
#include <string.h>
#include <errno.h>
#include <hal/nrf_ficr.h>

static bool imu_ok, touch_ok;
static uint32_t touch_ident;
static uint8_t encoded[synoring_DeviceInfo_size];
static size_t encoded_len;
static bool name_saved;
K_MUTEX_DEFINE(info_lock);

#define NAME_PREFIX "SynoRing_"
#define LEGACY_NAME_PREFIX "RingV1-"

static void default_name(char *out, size_t size, const char *prefix)
{
    char serial[17];
    devinfo_serial(serial, sizeof(serial));
    snprintf(out, size, "%s%s", prefix, serial + 12);
}

static int saved_name(const char *key, size_t len, settings_read_cb read_cb, void *arg, void *param)
{
    char name[27], legacy[27];
    ARG_UNUSED(key); ARG_UNUSED(param);
    name_saved = len > 0;
    if (len == 0 || len >= sizeof(name)) return 0;
    if (read_cb(arg, name, len) != (ssize_t)len) return 0;
    name[len] = '\0';
    // bt_set_name() persists the generated default as well, so rings that ran
    // older firmware hold "RingV1-XXXX" in storage. That is not a user choice:
    // let the current default replace it.
    default_name(legacy, sizeof(legacy), LEGACY_NAME_PREFIX);
    if (!strcmp(name, legacy)) name_saved = false;
    return 0;
}
void devinfo_check_saved_name(void)
{
    (void)settings_load_subtree_direct("bt/name", saved_name, NULL);
}

void devinfo_serial(char *out, size_t size)
{
    snprintf(out, size, "%08X%08X", (unsigned)nrf_ficr_deviceid_get(NRF_FICR, 1),
             (unsigned)nrf_ficr_deviceid_get(NRF_FICR, 0));
}

void devinfo_sensors(bool imu_present, bool touch_present, uint32_t touch_id)
{
    imu_ok = imu_present; touch_ok = touch_present; touch_ident = touch_id;
}

void devinfo_build(synoring_DeviceInfo *i)
{
    *i = (synoring_DeviceInfo)synoring_DeviceInfo_init_zero;
    i->boot_id = devclock_boot_id();
    i->proto_version = synoring_ProtocolVersion_PROTO_VERSION;
    devinfo_serial(i->serial, sizeof(i->serial));
    snprintf(i->model, sizeof(i->model), "SynoRing");
    snprintf(i->hw_revision, sizeof(i->hw_revision), "%s", CONFIG_SYNORING_HW_REV);
    snprintf(i->fw_version, sizeof(i->fw_version), "%s", APP_VERSION_STRING);
    snprintf(i->name, sizeof(i->name), "%s", bt_get_name());
    i->has_imu = i->has_touch = i->has_caps = true;
    snprintf(i->imu.model, sizeof(i->imu.model), "LSM6DSV16BX");
    i->imu.id = imu_ok ? 0x71 : 0; i->imu.present = imu_ok;
    snprintf(i->touch.model, sizeof(i->touch.model), "CY8CMBR3108");
    i->touch.id = touch_ident; i->touch.present = touch_ok; i->touch.electrodes = 6;
    const uint32_t odr[] = {30, 60, 120, 240, 480, 960}, afs[] = {2, 4, 8, 16};
    const uint32_t gfs[] = {250, 500, 1000, 2000};
    memcpy(i->caps.odr_hz, odr, sizeof(odr)); i->caps.odr_hz_count = ARRAY_SIZE(odr);
    memcpy(i->caps.accel_fs_g, afs, sizeof(afs)); i->caps.accel_fs_g_count = 4;
    memcpy(i->caps.gyro_fs_dps, gfs, sizeof(gfs)); i->caps.gyro_fs_dps_count = 4;
    i->caps.batch_min = 1; i->caps.batch_max = 12;
    // Advertise modes only after the profile engine has been initialized.
    i->caps.profiles_count = 5;
    for (int n = 0; n < 5; n++) i->caps.profiles[n] = (synoring_StreamProfile)n;
    i->caps.ota = IS_ENABLED(CONFIG_MCUMGR_GRP_IMG);
    i->caps.hard_reset_on_battery = pmic_hard_reset_on_battery();
    i->caps.orientation = imu_ok;
    i->caps.orientation_max_hz = IMU_ORIENTATION_MAX_HZ;
    i->caps.qvar = imu_ok && imu_has_qvar();
}

static int refresh(void)
{
    synoring_DeviceInfo i;
    devinfo_build(&i);
    return proto_encode(synoring_DeviceInfo_fields, &i, encoded, sizeof(encoded),
                        &encoded_len) ? 0 : -EIO;
}

int devinfo_init(void)
{
    char serial[17], name[27];
    devinfo_serial(serial, sizeof(serial));
    int rc = settings_runtime_set("bt/dis/serial", serial, strlen(serial));
    if (rc) return rc;
    rc = settings_runtime_set("bt/dis/hw", CONFIG_SYNORING_HW_REV, strlen(CONFIG_SYNORING_HW_REV));
    if (rc) return rc;
    rc = settings_runtime_set("bt/dis/fw", APP_VERSION_STRING, strlen(APP_VERSION_STRING));
    if (rc) return rc;
    if (!name_saved) {
        default_name(name, sizeof(name), NAME_PREFIX);
        rc = bt_set_name(name);
        if (rc) return rc;
    }
    return refresh();
}

int devinfo_set_name(const char *name)
{
    size_t len = strlen(name);
    int valid = device_name_validate(name, len);
    if (valid) return valid == -1 ? -ERANGE : -EINVAL;
    k_mutex_lock(&info_lock, K_FOREVER);
    // bt_set_name logs persistence failure but still returns zero in this
    // Zephyr revision. Persist explicitly first so Ack means durable success.
    int rc = settings_save_one("bt/name", name, len);
    if (!rc) rc = bt_set_name(name);
    if (!rc) rc = refresh();
    k_mutex_unlock(&info_lock);
    return rc;
}

size_t devinfo_read(uint8_t *buf, size_t size, size_t offset)
{
    k_mutex_lock(&info_lock, K_FOREVER);
    size_t n = offset <= encoded_len ? MIN(size, encoded_len - offset) : 0;
    if (n) memcpy(buf, encoded + offset, n);
    k_mutex_unlock(&info_lock);
    return n;
}
