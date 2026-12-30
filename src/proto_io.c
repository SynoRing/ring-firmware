#include "proto_io.h"
#include <pb_encode.h>
#include <pb_decode.h>

bool proto_encode(const pb_msgdesc_t *fields, const void *src,
                  uint8_t *buf, size_t bufsz, size_t *out_len)
{
    pb_ostream_t os = pb_ostream_from_buffer(buf, bufsz);
    if (!pb_encode(&os, fields, src)) {
        return false;
    }
    if (out_len) {
        *out_len = os.bytes_written;
    }
    return true;
}

bool proto_decode(const pb_msgdesc_t *fields, void *dst,
                  const uint8_t *buf, size_t len)
{
    pb_istream_t is = pb_istream_from_buffer(buf, len);
    return pb_decode(&is, fields, dst);
}
