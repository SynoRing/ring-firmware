#ifndef SYNORING_DEVICE_NAME_H_
#define SYNORING_DEVICE_NAME_H_
#include <stddef.h>
/* 0 valid, -1 length, -2 invalid UTF-8/control character. */
int device_name_validate(const char *name, size_t length);
#endif
