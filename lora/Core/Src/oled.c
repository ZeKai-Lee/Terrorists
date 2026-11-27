#include "oled.h"
#include "main.h"
#include <string.h>

/* ---------------- 软件 I2C：SCL=PB6, SDA=PB7 ---------------- */
#define OLED_PORT   GPIOB
#define OLED_SCL    GPIO_PIN_6
#define OLED_SDA    GPIO_PIN_7
#define OLED_ADDR   (0x3C << 1)

static uint8_t fb[8][128];          /* 8 页 × 128 列 */

static void dl(void) { for (volatile int i = 0; i < 90; i++) __NOP(); }

static void scl(int v) { HAL_GPIO_WritePin(OLED_PORT, OLED_SCL, v ? GPIO_PIN_SET : GPIO_PIN_RESET); }
static void sda(int v) { HAL_GPIO_WritePin(OLED_PORT, OLED_SDA, v ? GPIO_PIN_SET : GPIO_PIN_RESET); }

static void i2c_start(void)
{
    sda(1); scl(1); dl();
    sda(0); dl();
    scl(0);
}

static void i2c_stop(void)
{
    sda(0); scl(1); dl();
    sda(1); dl();
}

static void i2c_byte(uint8_t b)
{
    for (int i = 0; i < 8; i++) {
        scl(0);
        sda((b & 0x80) ? 1 : 0);
        b <<= 1;
        dl();
        scl(1);
        dl();
    }
    scl(0);          /* 第 9 个时钟：释放 SDA，忽略 ACK */
    sda(1);
    dl();
    scl(1);
    dl();
    scl(0);
}

static void oled_cmd(uint8_t c)
{
    i2c_start();
    i2c_byte(OLED_ADDR);
    i2c_byte(0x00);      /* 命令 */
    i2c_byte(c);
    i2c_stop();
}

static void oled_data(const uint8_t *d, uint16_t n)
{
    i2c_start();
    i2c_byte(OLED_ADDR);
    i2c_byte(0x40);      /* 数据 */
    for (uint16_t i = 0; i < n; i++) i2c_byte(d[i]);
    i2c_stop();
}

/* ---------------- 初始化 ---------------- */
static uint8_t s_page = 0;
static uint8_t s_dirty = 0;

void oled_init(void)
{
    GPIO_InitTypeDef gi = {0};

    __HAL_RCC_GPIOB_CLK_ENABLE();
    gi.Pin   = OLED_SCL | OLED_SDA;
    gi.Mode  = GPIO_MODE_OUTPUT_OD;
    gi.Pull  = GPIO_PULLUP;      /* 模块没外部上拉时靠内部上拉，防止波形上升沿拖慢 */
    gi.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(OLED_PORT, &gi);

    scl(1); sda(1);
    HAL_Delay(100);

    static const uint8_t init_seq[] = {
        0xAE,             /* 关显示 */
        0xD5, 0x80,       /* 时钟分频 */
        0xA8, 0x3F,       /* 复用率 1/64 */
        0xD3, 0x00,       /* 显示偏移 */
        0x40,             /* 起始行 */
        0x8D, 0x14,       /* 电荷泵开 */
        0x20, 0x02,       /* 页寻址模式（SH1106 兼容） */
        0xA1,             /* 段重映射 */
        0xC8,             /* COM 扫描方向 */
        0xDA, 0x12,       /* COM 引脚配置 */
        0x81, 0xCF,       /* 对比度 */
        0xD9, 0xF1,       /* 预充电 */
        0xDB, 0x40,       /* VCOMH */
        0xA4,             /* 显示跟随 RAM */
        0xA6,             /* 正常显示 */
        0x2E,             /* 关滚动 */
        0xAF              /* 开显示 */
    };
    for (uint16_t i = 0; i < sizeof(init_seq); i++) oled_cmd(init_seq[i]);

    memset(fb, 0, sizeof(fb));
    oled_flush_reset();
    while (oled_flush_page()) { }
}

void oled_clear(void) { memset(fb, 0, sizeof(fb)); }

void oled_flush_reset(void) { s_page = 0; s_dirty = 1; }

int oled_flush_page(void)
{
    if (!s_dirty) return 0;

    /* SH1106 的 132 列 RAM 有 2 列偏移，从第 2 列开始写；
     * 多发 2 个字节（内容为 0）把最左边两列也清干净 */
    oled_cmd(0xB0 | s_page);     /* 页地址 */
    oled_cmd(0x02);              /* 列地址低 4 位 = 2 */
    oled_cmd(0x10);              /* 列地址高 4 位 = 0 */
    oled_data(fb[s_page], 128);

    s_page++;
    if (s_page >= 8) { s_dirty = 0; return 0; }
    return 1;
}

/* 整屏一次性发送（用于动画，避免从上往下刷出扫描带） */
void oled_flush_all(void)
{
    for (uint8_t p = 0; p < 8; p++) {
        oled_cmd(0xB0 | p);
        oled_cmd(0x02);
        oled_cmd(0x10);
        oled_data(fb[p], 128);
    }
    s_dirty = 0;
}

/* ---------------- 绘图 ---------------- */
void oled_pixel(int x, int y, int on)
{
    if (x < 0 || x > 127 || y < 0 || y > 63) return;
    if (on) fb[y >> 3][x] |=  (uint8_t)(1u << (y & 7));
    else    fb[y >> 3][x] &= (uint8_t)~(1u << (y & 7));
}

void oled_line(int x0, int y0, int x1, int y1, int on)
{
    int dx = x1 - x0, dy = y1 - y0;
    int sx = (dx >= 0) ? 1 : -1;
    int sy = (dy >= 0) ? 1 : -1;
    if (dx < 0) dx = -dx;
    if (dy < 0) dy = -dy;
    int err = dx - dy;

    while (1) {
        oled_pixel(x0, y0, on);
        if (x0 == x1 && y0 == y1) break;
        int e2 = err << 1;
        if (e2 > -dy) { err -= dy; x0 += sx; }
        if (e2 <  dx) { err += dx; y0 += sy; }
    }
}

void oled_fill_rect(int x, int y, int w, int h, int on)
{
    for (int j = 0; j < h; j++)
        for (int i = 0; i < w; i++)
            oled_pixel(x + i, y + j, on);
}

void oled_fill_circle(int cx, int cy, int r, int on)
{
    for (int y = -r; y <= r; y++)
        for (int x = -r; x <= r; x++)
            if (x * x + y * y <= r * r) oled_pixel(cx + x, cy + y, on);
}

void oled_fill_ellipse(int cx, int cy, int rx, int ry, int on)
{
    int rx2 = rx * rx, ry2 = ry * ry;
    int lim = rx2 * ry2;
    for (int y = -ry; y <= ry; y++)
        for (int x = -rx; x <= rx; x++)
            if (x * x * ry2 + y * y * rx2 <= lim) oled_pixel(cx + x, cy + y, on);
}

void oled_ellipse(int cx, int cy, int rx, int ry, int on)
{
    /* 画实心再挖掉内圈，得到 1 像素宽的椭圆轮廓 */
    oled_fill_ellipse(cx, cy, rx, ry, on);
    if (rx > 1 && ry > 1) oled_fill_ellipse(cx, cy, rx - 1, ry - 1, !on);
}

void oled_circle(int cx, int cy, int r, int on)
{
    for (int y = -r; y <= r; y++)
        for (int x = -r; x <= r; x++) {
            int d = x * x + y * y;
            if (d <= r * r && d > (r - 1) * (r - 1)) oled_pixel(cx + x, cy + y, on);
        }
}

void oled_fill_tri(int x0, int y0, int x1, int y1, int x2, int y2, int on)
{
    int minx = x0 < x1 ? (x0 < x2 ? x0 : x2) : (x1 < x2 ? x1 : x2);
    int maxx = x0 > x1 ? (x0 > x2 ? x0 : x2) : (x1 > x2 ? x1 : x2);
    int miny = y0 < y1 ? (y0 < y2 ? y0 : y2) : (y1 < y2 ? y1 : y2);
    int maxy = y0 > y1 ? (y0 > y2 ? y0 : y2) : (y1 > y2 ? y1 : y2);

    for (int y = miny; y <= maxy; y++)
        for (int x = minx; x <= maxx; x++) {
            int d1 = (x - x1) * (y0 - y1) - (x0 - x1) * (y - y1);
            int d2 = (x - x2) * (y1 - y2) - (x1 - x2) * (y - y2);
            int d3 = (x - x0) * (y2 - y0) - (x2 - x0) * (y - y0);
            if ((d1 >= 0 && d2 >= 0 && d3 >= 0) ||
                (d1 <= 0 && d2 <= 0 && d3 <= 0))
                oled_pixel(x, y, on);
        }
}

/* ---------------- 5x7 字体 ---------------- */
static const uint8_t *glyph(char c)
{
    static const uint8_t g_space[5] = {0x00,0x00,0x00,0x00,0x00};
    static const uint8_t g_dot[5]   = {0x00,0x60,0x60,0x00,0x00};
    static const uint8_t g_pct[5]   = {0x23,0x13,0x08,0x64,0x62};
    static const uint8_t g_V[5]     = {0x1F,0x20,0x40,0x20,0x1F};
    static const uint8_t g_U[5]     = {0x3F,0x40,0x40,0x40,0x3F};
    static const uint8_t g_S[5]     = {0x26,0x49,0x49,0x49,0x32};
    static const uint8_t g_B[5]     = {0x7F,0x49,0x49,0x49,0x36};

    static const uint8_t d[10][5] = {
        {0x3E,0x51,0x49,0x45,0x3E},  /* 0 */
        {0x00,0x42,0x7F,0x40,0x00},  /* 1 */
        {0x42,0x61,0x51,0x49,0x46},  /* 2 */
        {0x21,0x41,0x45,0x4B,0x31},  /* 3 */
        {0x18,0x14,0x12,0x7F,0x10},  /* 4 */
        {0x27,0x45,0x45,0x45,0x39},  /* 5 */
        {0x3C,0x4A,0x49,0x49,0x30},  /* 6 */
        {0x01,0x71,0x09,0x05,0x03},  /* 7 */
        {0x36,0x49,0x49,0x49,0x36},  /* 8 */
        {0x06,0x49,0x49,0x29,0x1E}   /* 9 */
    };

    if (c >= '0' && c <= '9') return d[c - '0'];
    switch (c) {
        case '.': return g_dot;
        case '%': return g_pct;
        case 'V': return g_V;
        case 'U': return g_U;
        case 'S': return g_S;
        case 'B': return g_B;
        default:  return g_space;
    }
}

void oled_text(int x, int y, const char *s, uint8_t scale)
{
    while (*s) {
        const uint8_t *g = glyph(*s++);
        for (int col = 0; col < 5; col++) {
            uint8_t bits = g[col];
            for (int row = 0; row < 7; row++) {
                if (bits & (1u << row)) {
                    for (int dx = 0; dx < scale; dx++)
                        for (int dy = 0; dy < scale; dy++)
                            oled_pixel(x + col * scale + dx, y + row * scale + dy, 1);
                }
            }
        }
        x += 6 * scale;
    }
}

/* ---------------- 预设画面 ---------------- */
void oled_battery_icon(int x, int y, int pct)
{
    /* 外壳 40x20，右侧正极 */
    oled_line(x,      y,      x + 39, y,      1);
    oled_line(x,      y + 19, x + 39, y + 19, 1);
    oled_line(x,      y,      x,      y + 19, 1);
    oled_line(x + 39, y,      x + 39, y + 19, 1);
    oled_fill_rect(x + 40, y + 6, 3, 8, 1);

    int w = (pct * 34) / 100;
    if (w > 0) oled_fill_rect(x + 3, y + 3, w, 14, 1);
}
