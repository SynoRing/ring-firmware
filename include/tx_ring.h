#ifndef SYNORING_TX_RING_H_
#define SYNORING_TX_RING_H_
#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>
#include <string.h>
/* Enough for one second at 240 Hz with batches split to ATT MTU. */
#define TX_RING_COUNT 128
#define TX_FRAME_SIZE 244
struct tx_frame { uint16_t len; uint8_t data[TX_FRAME_SIZE]; };
struct tx_ring { struct tx_frame frames[TX_RING_COUNT]; size_t head, count; };
static inline void tx_ring_clear(struct tx_ring *r) { r->head = r->count = 0; }
static inline bool tx_ring_push(struct tx_ring *r, const uint8_t *data, size_t len, size_t limit)
{
    bool dropped = false;
    if (limit < 1) limit = 1;
    if (limit > TX_RING_COUNT) limit = TX_RING_COUNT;
    while (r->count >= limit) {
        r->head = (r->head + 1) % TX_RING_COUNT; r->count--; dropped = true;
    }
    struct tx_frame *f = &r->frames[(r->head + r->count++) % TX_RING_COUNT];
    f->len = len; memcpy(f->data, data, len);
    return dropped;
}
static inline struct tx_frame *tx_ring_front(struct tx_ring *r)
{ return r->count ? &r->frames[r->head] : NULL; }
static inline void tx_ring_pop(struct tx_ring *r)
{ if (r->count) { r->head = (r->head + 1) % TX_RING_COUNT; r->count--; } }
#endif
