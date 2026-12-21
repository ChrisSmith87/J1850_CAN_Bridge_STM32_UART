#pragma once
#include <stdint.h>
#include <stddef.h>
typedef struct { int dummy; } SerialPort;
int Serial_available(SerialPort *p); int Serial_read(SerialPort *p);
size_t Serial_write(SerialPort *p, const uint8_t *b, size_t n);
