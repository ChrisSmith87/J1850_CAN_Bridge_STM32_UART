#pragma once
#include <stdint.h>
#include <stdbool.h>
#define J1850_MAX_MSG_SIZE 12u
typedef struct { int rxEnabled; } J1850;
bool J1850_send(J1850 *bus, uint8_t *msg_buf, int nbytes);
void J1850_setRxEnabled(J1850 *bus, int enabled);
