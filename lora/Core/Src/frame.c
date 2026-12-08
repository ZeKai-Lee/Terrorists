#include <stdint.h>

void frame_build(uint8_t *buf, uint8_t key,
                 uint8_t joy_lx, uint8_t joy_ly,
                 uint8_t joy_rx, uint8_t joy_ry)
{
    static uint8_t seq = 0;

    buf[0] = 0xAA;
    buf[1] = key;
    buf[2] = seq++;
    buf[3] = joy_lx;
    buf[4] = joy_ly;
    buf[5] = joy_rx;
    buf[6] = joy_ry;

    buf[7] = 0;

    for (uint8_t i = 0; i < 7; i++)
    {
        buf[7] ^= buf[i];
    }
}
