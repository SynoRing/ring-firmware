#include "status_transport.h"
#include "proto_io.h"
#include <string.h>
#include <errno.h>

int status_blob_read(struct status_blob *c, status_encode_fn fill, void *out,
                     uint16_t capacity, uint16_t offset, int64_t now)
{
    if (!offset) {
        c->valid = false;
        c->size = fill ? fill(c->data, sizeof(c->data)) : 0;
        if (!c->size || c->size > sizeof(c->data)) return -EIO;
        c->expires_ms = now + STATUS_READ_TTL_MS;
        c->valid = true;
    }
    if (!c->valid || now >= c->expires_ms) { c->valid = false; return -ESTALE; }
    if (offset > c->size) return -EINVAL;
    size_t count = c->size - offset;
    if (count > capacity) count = capacity;
    memcpy(out, c->data + offset, count);
    return (int)count;
}

int status_encode_notify(synoring_DeviceStatus *s, size_t limit,
                         uint8_t *out, size_t capacity, size_t *size)
{
    *size = 0;
    if (s->has_power_diagnostics) {
        s->power_diagnostics.raw_registers.size = 0;
        s->power_diagnostics.raw_presence = synoring_PowerRawPresence_POWER_RAW_OMITTED;
        s->power_diagnostics.has_boot = false;
    }
    size_t n = 0;
    if (!proto_encode(synoring_DeviceStatus_fields, s, out, capacity, &n)) return -ENOBUFS;
    if (n > limit && s->has_power_diagnostics) {
        s->has_power_diagnostics = false;
        if (!proto_encode(synoring_DeviceStatus_fields, s, out, capacity, &n)) return -ENOBUFS;
    }
    if (n > limit) return -EMSGSIZE;
    *size = n;
    return 0;
}
