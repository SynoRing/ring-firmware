#ifndef SYNORING_STATUS_TRANSPORT_H
#define SYNORING_STATUS_TRANSPORT_H
#include "synoring.pb.h"
#include <stddef.h>
#include <stdint.h>
#include <stdbool.h>
#define STATUS_READ_TTL_MS 30000
struct status_blob {
    uint8_t data[synoring_DeviceStatus_size];
    uint16_t size;
    bool valid;
    int64_t expires_ms;
};
typedef uint16_t (*status_encode_fn)(uint8_t *, uint16_t);
/* Caller serializes access and invalidates on connection lifecycle changes. */
int status_blob_read(struct status_blob *cache, status_encode_fn fill, void *out,
                     uint16_t capacity, uint16_t offset, int64_t now_ms);
/* Mutates a caller-owned full status into compact/legacy, never changes sample metadata. */
int status_encode_notify(synoring_DeviceStatus *status, size_t payload_limit,
                         uint8_t *out, size_t capacity, size_t *size);
#endif
