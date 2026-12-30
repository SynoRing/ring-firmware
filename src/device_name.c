#include "device_name.h"
#include <stdint.h>

int device_name_validate(const char *name, size_t length)
{
    if (!name || length < 1 || length > 26) return -1;
    for (size_t i = 0; i < length;) {
        uint32_t c = (unsigned char)name[i++];
        unsigned n = 0;
        uint32_t minimum = 0;
        if (c < 0x80) { }
        else if (c >= 0xc2 && c <= 0xdf) { c &= 0x1f; n = 1; minimum = 0x80; }
        else if (c >= 0xe0 && c <= 0xef) { c &= 0xf; n = 2; minimum = 0x800; }
        else if (c >= 0xf0 && c <= 0xf4) { c &= 7; n = 3; minimum = 0x10000; }
        else return -2;
        if (i + n > length) return -2;
        while (n--) {
            unsigned b = (unsigned char)name[i++];
            if ((b & 0xc0) != 0x80) return -2;
            c = (c << 6) | (b & 0x3f);
        }
        if (c < minimum || c > 0x10ffff || (c >= 0xd800 && c <= 0xdfff) ||
            c < 0x20 || (c >= 0x7f && c <= 0x9f) ||
            (c & 0xffff) >= 0xfffe) return -2;
    }
    return 0;
}
