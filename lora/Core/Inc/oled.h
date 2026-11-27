#ifndef __OLED_H
#define __OLED_H

#include <stdint.h>

/* 128x64 OLED（SH1106/SSD1306 兼容），软件 I2C：SCL=PB6，SDA=PB7 */
void oled_init(void);
void oled_clear(void);

/* 基本绘图（坐标 0..127 / 0..63） */
void oled_pixel(int x, int y, int on);
void oled_line(int x0, int y0, int x1, int y1, int on);
void oled_fill_rect(int x, int y, int w, int h, int on);
void oled_circle(int cx, int cy, int r, int on);
void oled_fill_circle(int cx, int cy, int r, int on);
void oled_fill_ellipse(int cx, int cy, int rx, int ry, int on);
void oled_ellipse(int cx, int cy, int rx, int ry, int on);
void oled_fill_tri(int x0, int y0, int x1, int y1, int x2, int y2, int on);

/* 5x7 字体：scale=1 时一个字符占 6x8 像素 */
void oled_text(int x, int y, const char *s, uint8_t scale);

/* 预设画面 */
void oled_battery_icon(int x, int y, int pct);

/* 分页刷新：一次只发一页（128 字节），避免长时间占用主循环 */
void oled_flush_reset(void);
int  oled_flush_page(void);   /* 1 = 还有下一页，0 = 全部发完 */
void oled_flush_all(void);    /* 整屏一次性发送 */

#endif
