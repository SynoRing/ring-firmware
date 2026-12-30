#ifndef SYNORING_PROTO_IO_H_
#define SYNORING_PROTO_IO_H_

#include <stddef.h>
#include <stdbool.h>
#include <stdint.h>
#include <pb.h>

/* Encode a message into buf. Returns true on success and writes the encoded
 * length in bytes to *out_len. */
bool proto_encode(const pb_msgdesc_t *fields, const void *src,
                  uint8_t *buf, size_t bufsz, size_t *out_len);

/* Decode buf into dst. Returns true on success. dst must first be initialized
 * with the matching *_init_zero. */
bool proto_decode(const pb_msgdesc_t *fields, void *dst,
                  const uint8_t *buf, size_t len);

#endif /* SYNORING_PROTO_IO_H_ */
