#ifndef FRAME_H
#define FRAME_H

#include <stdint.h>

#define FRAME_LEN 8

void frame_build(uint8_t *buf, uint8_t key,
                 uint8_t joy_lx, uint8_t joy_ly,
                 uint8_t joy_rx, uint8_t joy_ry);

#endif