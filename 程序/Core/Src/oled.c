#include "oled.h"
#include "oledfont.h"
#include <stdlib.h>
#include <string.h>

static uint8_t OLED_GRAM[128][8];

void OLED_WR_Byte(uint8_t dat, uint8_t cmd)
{
    if (cmd)
        OLED_DC_Set();
    else
        OLED_DC_Clr();
    OLED_CS_Clr();
    HAL_SPI_Transmit(&hspi2, &dat, 1, HAL_MAX_DELAY);
    OLED_CS_Set();
    OLED_DC_Set();
}

static void OLED_WR_Bulk(uint8_t *buf, uint16_t len)
{
    OLED_DC_Set();
    OLED_CS_Clr();
    HAL_SPI_Transmit(&hspi2, buf, len, HAL_MAX_DELAY);
    OLED_CS_Set();
}

void OLED_Refresh_Gram(void)
{
    uint8_t i, n;
    uint8_t page_buf[128];
    for (i = 0; i < 8; i++)
    {
        OLED_WR_Byte(0xb0 + i, OLED_CMD);
        OLED_WR_Byte(0x00, OLED_CMD);
        OLED_WR_Byte(0x10, OLED_CMD);
        for (n = 0; n < 128; n++)
            page_buf[n] = OLED_GRAM[n][i];
        OLED_WR_Bulk(page_buf, 128);
    }
}

void OLED_Display_On(void)
{
    OLED_WR_Byte(0X8D, OLED_CMD);
    OLED_WR_Byte(0X14, OLED_CMD);
    OLED_WR_Byte(0XAF, OLED_CMD);
}

void OLED_Display_Off(void)
{
    OLED_WR_Byte(0X8D, OLED_CMD);
    OLED_WR_Byte(0X10, OLED_CMD);
    OLED_WR_Byte(0XAE, OLED_CMD);
}

void OLED_Clear(void)
{
    uint8_t i, n;
    for (i = 0; i < 8; i++)
        for (n = 0; n < 128; n++)
            OLED_GRAM[n][i] = 0X00;
    OLED_Refresh_Gram();
}

void OLED_ClearGRAM(void)
{
    memset(OLED_GRAM, 0, sizeof(OLED_GRAM));
}

void OLED_DrawPoint(uint8_t x, uint8_t y, uint8_t t)
{
    uint8_t pos, bx, temp = 0;
    if (x > 127 || y > 63) return;
    pos = 7 - y / 8;
    bx = y % 8;
    temp = 1 << (7 - bx);
    if (t) OLED_GRAM[x][pos] |= temp;
    else OLED_GRAM[x][pos] &= ~temp;
}

void OLED_ShowChar(uint8_t x, uint8_t y, uint8_t chr, uint8_t size, uint8_t mode)
{
    uint8_t temp, t, t1;
    uint8_t y0 = y;
    chr = chr - ' ';
    for (t = 0; t < size; t++)
    {
        if (size == 12) temp = oled_asc2_1206[chr][t];
        else temp = oled_asc2_1608[chr][t];
        for (t1 = 0; t1 < 8; t1++)
        {
            if (temp & 0x80) OLED_DrawPoint(x, y, mode);
            else OLED_DrawPoint(x, y, !mode);
            temp <<= 1;
            y++;
            if ((y - y0) == size)
            {
                y = y0;
                x++;
                break;
            }
        }
    }
}

static uint32_t oled_pow(uint8_t m, uint8_t n)
{
    uint32_t result = 1;
    while (n--) result *= m;
    return result;
}

void OLED_ShowNumber(uint8_t x, uint8_t y, uint32_t num, uint8_t len, uint8_t size)
{
    uint8_t t, temp;
    uint8_t enshow = 0;
    for (t = 0; t < len; t++)
    {
        temp = (num / oled_pow(10, len - t - 1)) % 10;
        if (enshow == 0 && t < (len - 1))
        {
            if (temp == 0)
            {
                OLED_ShowChar(x + (size / 2) * t, y, ' ', size, 1);
                continue;
            }
            else enshow = 1;
        }
        OLED_ShowChar(x + (size / 2) * t, y, temp + '0', size, 1);
    }
}

void OLED_ShowString(uint8_t x, uint8_t y, const uint8_t *p)
{
#define MAX_CHAR_POSX 122
#define MAX_CHAR_POSY 58
    while (*p != '\0')
    {
        if (x > MAX_CHAR_POSX) { x = 0; y += 16; }
        if (y > MAX_CHAR_POSY) { y = x = 0; OLED_Clear(); }
        OLED_ShowChar(x, y, *p, 12, 1);
        x += 8;
        p++;
    }
}

void OLED_Init(void)
{
    OLED_CS_Set();
    HAL_Delay(100);

    OLED_WR_Byte(0xAE, OLED_CMD);
    OLED_WR_Byte(0xD5, OLED_CMD);
    OLED_WR_Byte(80, OLED_CMD);
    OLED_WR_Byte(0xA8, OLED_CMD);
    OLED_WR_Byte(0x3F, OLED_CMD);
    OLED_WR_Byte(0xD3, OLED_CMD);
    OLED_WR_Byte(0x00, OLED_CMD);
    OLED_WR_Byte(0x40, OLED_CMD);
    OLED_WR_Byte(0x8D, OLED_CMD);
    OLED_WR_Byte(0x14, OLED_CMD);
    OLED_WR_Byte(0x20, OLED_CMD);
    OLED_WR_Byte(0x02, OLED_CMD);
    OLED_WR_Byte(0xA1, OLED_CMD);
    OLED_WR_Byte(0xC0, OLED_CMD);
    OLED_WR_Byte(0xDA, OLED_CMD);
    OLED_WR_Byte(0x12, OLED_CMD);
    OLED_WR_Byte(0x81, OLED_CMD);
    OLED_WR_Byte(0xEF, OLED_CMD);
    OLED_WR_Byte(0xD9, OLED_CMD);
    OLED_WR_Byte(0xf1, OLED_CMD);
    OLED_WR_Byte(0xDB, OLED_CMD);
    OLED_WR_Byte(0x30, OLED_CMD);
    OLED_WR_Byte(0xA4, OLED_CMD);
    OLED_WR_Byte(0xA6, OLED_CMD);
    OLED_WR_Byte(0xAF, OLED_CMD);
    OLED_Clear();
}

void OLED_Set_Pos(uint8_t x, uint8_t y)
{
    OLED_WR_Byte(0xb0 + y, OLED_CMD);
    OLED_WR_Byte(((x & 0xf0) >> 4) | 0x10, OLED_CMD);
    OLED_WR_Byte((x & 0x0f), OLED_CMD);
}

static int* FenJie_float(float fudian)
{
    static int tmp[3];
    float temp = fudian;
    if (temp < 0) temp = -temp, tmp[2] = -1;
    else tmp[2] = 1;
    tmp[0] = (int)temp;
    tmp[1] = (temp - tmp[0]) * 1000;
    return tmp;
}

void oled_showfloat(float needtoshow, uint8_t show_x, uint8_t show_y, uint8_t zs_num, uint8_t xs_num)
{
    int* p = FenJie_float(needtoshow);
    if (p[2] > 0) OLED_ShowChar(show_x, show_y, '+', 12, 1);
    else OLED_ShowChar(show_x, show_y, '-', 12, 1);
    OLED_ShowNumber(show_x + 8, show_y, p[0], zs_num, 12);
    OLED_ShowChar(show_x + 6 + 8 * zs_num, show_y, '.', 12, 1);
    if (p[1] < 100)
    {
        if (xs_num == 3)
        {
            OLED_ShowNumber(show_x + 12 + 8 * zs_num, show_y, 0, 1, 12);
            if (p[1] >= 10)
                OLED_ShowNumber(show_x + 18 + 8 * zs_num, show_y, p[1], 2, 12);
            else
                OLED_ShowNumber(show_x + 18 + 8 * zs_num, show_y, 0, 1, 12),
                OLED_ShowNumber(show_x + 24 + 8 * zs_num, show_y, p[1], 1, 12);
        }
        else
        {
            if (p[1] >= 0 && p[1] < 100)
                OLED_ShowNumber(show_x + 12 + 8 * zs_num, show_y, 0, 1, 12);
            OLED_ShowNumber(show_x + 18 + 8 * zs_num, show_y, p[1] / 10, 1, 12);
        }
    }
    else
    {
        if (xs_num == 3)
            OLED_ShowNumber(show_x + 12 + 8 * zs_num, show_y, p[1], 3, 12);
        else
            OLED_ShowNumber(show_x + 12 + 8 * zs_num, show_y, p[1] / 10, 2, 12);
    }
}
