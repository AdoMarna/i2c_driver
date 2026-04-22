/* =========================================================
 * ssd1306.c — SSD1306 OLED driver using our homemade I2C driver
 *
 * No Adafruit, no Wire.h, no GFX library.
 * We send raw I2C bytes using i2c_write() from i2c_master.c.
 *
 * The SSD1306 I2C protocol is simple:
 *   [START] [addr<<1|0] [control_byte] [payload bytes...] [STOP]
 *
 * control_byte = 0x00 → payload is command(s)
 * control_byte = 0x40 → payload is display data (pixels)
 *
 * For a multi-command init sequence we can chain multiple
 * commands in one I2C transaction by keeping the bus open.
 * ========================================================= */

#include "ssd1306.h"
#include <string.h>

/* Local framebuffer — 1 bit per pixel, 1024 bytes total.
 * Organised as pages: buf[page * 128 + col]
 * Within each byte, bit 0 is the top pixel of the page,
 * bit 7 is the bottom pixel. */
static uint8_t s_framebuf[SSD1306_BUF_SIZE];

/* =========================================================
 * 5x8 pixel ASCII font (characters 0x20..0x7E)
 *
 * Each character is 5 columns wide, each column is 8 bits tall.
 * Row 0 (bit 0) is at the top of the character.
 *
 * This is a classic embedded font — every microcontroller
 * programmer has seen it at some point. We include only
 * printable ASCII to keep code size reasonable. */
static const uint8_t font5x8[][5] = {
    /* 0x20 ' ' */ { 0x00, 0x00, 0x00, 0x00, 0x00 },
    /* 0x21 '!' */ { 0x00, 0x00, 0x5F, 0x00, 0x00 },
    /* 0x22 '"' */ { 0x00, 0x07, 0x00, 0x07, 0x00 },
    /* 0x23 '#' */ { 0x14, 0x7F, 0x14, 0x7F, 0x14 },
    /* 0x24 '$' */ { 0x24, 0x2A, 0x7F, 0x2A, 0x12 },
    /* 0x25 '%' */ { 0x23, 0x13, 0x08, 0x64, 0x62 },
    /* 0x26 '&' */ { 0x36, 0x49, 0x55, 0x22, 0x50 },
    /* 0x27 '\''*/ { 0x00, 0x05, 0x03, 0x00, 0x00 },
    /* 0x28 '(' */ { 0x00, 0x1C, 0x22, 0x41, 0x00 },
    /* 0x29 ')' */ { 0x00, 0x41, 0x22, 0x1C, 0x00 },
    /* 0x2A '*' */ { 0x14, 0x08, 0x3E, 0x08, 0x14 },
    /* 0x2B '+' */ { 0x08, 0x08, 0x3E, 0x08, 0x08 },
    /* 0x2C ',' */ { 0x00, 0x50, 0x30, 0x00, 0x00 },
    /* 0x2D '-' */ { 0x08, 0x08, 0x08, 0x08, 0x08 },
    /* 0x2E '.' */ { 0x00, 0x60, 0x60, 0x00, 0x00 },
    /* 0x2F '/' */ { 0x20, 0x10, 0x08, 0x04, 0x02 },
    /* 0x30 '0' */ { 0x3E, 0x51, 0x49, 0x45, 0x3E },
    /* 0x31 '1' */ { 0x00, 0x42, 0x7F, 0x40, 0x00 },
    /* 0x32 '2' */ { 0x42, 0x61, 0x51, 0x49, 0x46 },
    /* 0x33 '3' */ { 0x21, 0x41, 0x45, 0x4B, 0x31 },
    /* 0x34 '4' */ { 0x18, 0x14, 0x12, 0x7F, 0x10 },
    /* 0x35 '5' */ { 0x27, 0x45, 0x45, 0x45, 0x39 },
    /* 0x36 '6' */ { 0x3C, 0x4A, 0x49, 0x49, 0x30 },
    /* 0x37 '7' */ { 0x01, 0x71, 0x09, 0x05, 0x03 },
    /* 0x38 '8' */ { 0x36, 0x49, 0x49, 0x49, 0x36 },
    /* 0x39 '9' */ { 0x06, 0x49, 0x49, 0x29, 0x1E },
    /* 0x3A ':' */ { 0x00, 0x36, 0x36, 0x00, 0x00 },
    /* 0x3B ';' */ { 0x00, 0x56, 0x36, 0x00, 0x00 },
    /* 0x3C '<' */ { 0x08, 0x14, 0x22, 0x41, 0x00 },
    /* 0x3D '=' */ { 0x14, 0x14, 0x14, 0x14, 0x14 },
    /* 0x3E '>' */ { 0x00, 0x41, 0x22, 0x14, 0x08 },
    /* 0x3F '?' */ { 0x02, 0x01, 0x51, 0x09, 0x06 },
    /* 0x40 '@' */ { 0x32, 0x49, 0x79, 0x41, 0x3E },
    /* 0x41 'A' */ { 0x7E, 0x11, 0x11, 0x11, 0x7E },
    /* 0x42 'B' */ { 0x7F, 0x49, 0x49, 0x49, 0x36 },
    /* 0x43 'C' */ { 0x3E, 0x41, 0x41, 0x41, 0x22 },
    /* 0x44 'D' */ { 0x7F, 0x41, 0x41, 0x22, 0x1C },
    /* 0x45 'E' */ { 0x7F, 0x49, 0x49, 0x49, 0x41 },
    /* 0x46 'F' */ { 0x7F, 0x09, 0x09, 0x09, 0x01 },
    /* 0x47 'G' */ { 0x3E, 0x41, 0x49, 0x49, 0x7A },
    /* 0x48 'H' */ { 0x7F, 0x08, 0x08, 0x08, 0x7F },
    /* 0x49 'I' */ { 0x00, 0x41, 0x7F, 0x41, 0x00 },
    /* 0x4A 'J' */ { 0x20, 0x40, 0x41, 0x3F, 0x01 },
    /* 0x4B 'K' */ { 0x7F, 0x08, 0x14, 0x22, 0x41 },
    /* 0x4C 'L' */ { 0x7F, 0x40, 0x40, 0x40, 0x40 },
    /* 0x4D 'M' */ { 0x7F, 0x02, 0x0C, 0x02, 0x7F },
    /* 0x4E 'N' */ { 0x7F, 0x04, 0x08, 0x10, 0x7F },
    /* 0x4F 'O' */ { 0x3E, 0x41, 0x41, 0x41, 0x3E },
    /* 0x50 'P' */ { 0x7F, 0x09, 0x09, 0x09, 0x06 },
    /* 0x51 'Q' */ { 0x3E, 0x41, 0x51, 0x21, 0x5E },
    /* 0x52 'R' */ { 0x7F, 0x09, 0x19, 0x29, 0x46 },
    /* 0x53 'S' */ { 0x46, 0x49, 0x49, 0x49, 0x31 },
    /* 0x54 'T' */ { 0x01, 0x01, 0x7F, 0x01, 0x01 },
    /* 0x55 'U' */ { 0x3F, 0x40, 0x40, 0x40, 0x3F },
    /* 0x56 'V' */ { 0x1F, 0x20, 0x40, 0x20, 0x1F },
    /* 0x57 'W' */ { 0x3F, 0x40, 0x38, 0x40, 0x3F },
    /* 0x58 'X' */ { 0x63, 0x14, 0x08, 0x14, 0x63 },
    /* 0x59 'Y' */ { 0x07, 0x08, 0x70, 0x08, 0x07 },
    /* 0x5A 'Z' */ { 0x61, 0x51, 0x49, 0x45, 0x43 },
    /* 0x5B '[' */ { 0x00, 0x7F, 0x41, 0x41, 0x00 },
    /* 0x5C '\\'*/ { 0x02, 0x04, 0x08, 0x10, 0x20 },
    /* 0x5D ']' */ { 0x00, 0x41, 0x41, 0x7F, 0x00 },
    /* 0x5E '^' */ { 0x04, 0x02, 0x01, 0x02, 0x04 },
    /* 0x5F '_' */ { 0x40, 0x40, 0x40, 0x40, 0x40 },
    /* 0x60 '`' */ { 0x00, 0x01, 0x02, 0x04, 0x00 },
    /* 0x61 'a' */ { 0x20, 0x54, 0x54, 0x54, 0x78 },
    /* 0x62 'b' */ { 0x7F, 0x48, 0x44, 0x44, 0x38 },
    /* 0x63 'c' */ { 0x38, 0x44, 0x44, 0x44, 0x20 },
    /* 0x64 'd' */ { 0x38, 0x44, 0x44, 0x48, 0x7F },
    /* 0x65 'e' */ { 0x38, 0x54, 0x54, 0x54, 0x18 },
    /* 0x66 'f' */ { 0x08, 0x7E, 0x09, 0x01, 0x02 },
    /* 0x67 'g' */ { 0x0C, 0x52, 0x52, 0x52, 0x3E },
    /* 0x68 'h' */ { 0x7F, 0x08, 0x04, 0x04, 0x78 },
    /* 0x69 'i' */ { 0x00, 0x44, 0x7D, 0x40, 0x00 },
    /* 0x6A 'j' */ { 0x20, 0x40, 0x44, 0x3D, 0x00 },
    /* 0x6B 'k' */ { 0x7F, 0x10, 0x28, 0x44, 0x00 },
    /* 0x6C 'l' */ { 0x00, 0x41, 0x7F, 0x40, 0x00 },
    /* 0x6D 'm' */ { 0x7C, 0x04, 0x18, 0x04, 0x78 },
    /* 0x6E 'n' */ { 0x7C, 0x08, 0x04, 0x04, 0x78 },
    /* 0x6F 'o' */ { 0x38, 0x44, 0x44, 0x44, 0x38 },
    /* 0x70 'p' */ { 0x7C, 0x14, 0x14, 0x14, 0x08 },
    /* 0x71 'q' */ { 0x08, 0x14, 0x14, 0x18, 0x7C },
    /* 0x72 'r' */ { 0x7C, 0x08, 0x04, 0x04, 0x08 },
    /* 0x73 's' */ { 0x48, 0x54, 0x54, 0x54, 0x20 },
    /* 0x74 't' */ { 0x04, 0x3F, 0x44, 0x40, 0x20 },
    /* 0x75 'u' */ { 0x3C, 0x40, 0x40, 0x20, 0x7C },
    /* 0x76 'v' */ { 0x1C, 0x20, 0x40, 0x20, 0x1C },
    /* 0x77 'w' */ { 0x3C, 0x40, 0x30, 0x40, 0x3C },
    /* 0x78 'x' */ { 0x44, 0x28, 0x10, 0x28, 0x44 },
    /* 0x79 'y' */ { 0x0C, 0x50, 0x50, 0x50, 0x3C },
    /* 0x7A 'z' */ { 0x44, 0x64, 0x54, 0x4C, 0x44 },
    /* 0x7B '{' */ { 0x00, 0x08, 0x36, 0x41, 0x00 },
    /* 0x7C '|' */ { 0x00, 0x00, 0x7F, 0x00, 0x00 },
    /* 0x7D '}' */ { 0x00, 0x41, 0x36, 0x08, 0x00 },
    /* 0x7E '~' */ { 0x10, 0x08, 0x08, 0x10, 0x08 },
};

/* =========================================================
 * Helper: send one command byte to the SSD1306
 *
 * Format: [ADDR][0x00][cmd]
 * 0x00 is the control byte meaning "what follows is a command"
 * ========================================================= */
static i2c_err_t ssd1306_send_cmd(int port, uint8_t addr, uint8_t cmd)
{
    uint8_t buf[2] = { SSD1306_CTRL_CMD, cmd };
    return i2c_write(port, addr, buf, 2, true);
}

/* Send two command bytes in one transaction (used for 2-byte commands) */
static i2c_err_t ssd1306_send_cmd2(int port, uint8_t addr, uint8_t cmd, uint8_t arg)
{
    uint8_t buf[3] = { SSD1306_CTRL_CMD, cmd, arg };
    return i2c_write(port, addr, buf, 3, true);
}

/* =========================================================
 * ssd1306_init — send the initialisation command sequence
 *
 * This sequence comes from the SSD1306 datasheet section 2,
 * "Application Note — Software Initialisation Flow", adapted
 * for a 128x64 display with an internal charge pump (VCC=3.3V).
 *
 * The order matters: some settings must be applied while the
 * display is off, otherwise the chip ignores them silently
 * (which cost me two hours of debugging the first time).
 * ========================================================= */
/* Shorthand to bail out of ssd1306_init on first I2C error */
#define INIT_CMD1(cmd)       do { err = ssd1306_send_cmd (i2c_port, i2c_addr, (cmd));        if (err != I2C_OK) return err; } while(0)
#define INIT_CMD2(cmd, arg)  do { err = ssd1306_send_cmd2(i2c_port, i2c_addr, (cmd), (arg)); if (err != I2C_OK) return err; } while(0)

i2c_err_t ssd1306_init(int i2c_port, uint8_t i2c_addr)
{
    i2c_err_t err;

    /* Turn off display before changing configuration.
     * Modifying oscillator frequency while display is on can
     * cause visible glitches or corrupt the RAM content. */
    INIT_CMD1(SSD1306_CMD_DISPLAY_OFF);

    /* Set oscillator frequency and clock divider.
     * High nibble = oscillator frequency (0x8 = datasheet recommended)
     * Low nibble  = divide ratio minus 1 (0x0 = divide by 1)
     * Result: fastest clock for smoothest refresh */
    INIT_CMD2(SSD1306_CMD_SET_CLK_DIV, 0x80);

    /* Set multiplex ratio: how many COM lines are active.
     * For 64-row display: 64 - 1 = 63 = 0x3F */
    INIT_CMD2(SSD1306_CMD_SET_MUX_RATIO, 0x3F);

    /* Display offset: vertical shift of the display start.
     * 0 = no shift, start from row 0 */
    INIT_CMD2(SSD1306_CMD_SET_DISP_OFFSET, 0x00);

    /* Start line: which RAM row maps to the first visible row.
     * 0x40 = line 0 (no offset). The lower 6 bits encode the line number. */
    INIT_CMD1(SSD1306_CMD_SET_START_LINE | 0x00);

    /* Charge pump: we use the internal 7.5V pump (no external VCCI needed).
     * This is specific to modules with a built-in boost converter.
     * External VCC modules should use 0x10 (disable) instead of 0x14. */
    INIT_CMD2(SSD1306_CMD_CHARGE_PUMP, SSD1306_CMD_CHARGE_PUMP_ON);

    /* Horizontal addressing mode: after filling each row, the column
     * pointer wraps to the next page automatically.
     * This lets us blast the entire framebuffer in one I2C transaction. */
    INIT_CMD2(SSD1306_CMD_SET_MEM_MODE, SSD1306_CMD_MEM_MODE_HORIZ);

    /* Segment re-map: 0xA1 mirrors the display horizontally.
     * Most modules need 0xA1 to match physical pin layout.
     * If text appears mirrored, change to 0xA0. */
    INIT_CMD1(SSD1306_CMD_SET_SEG_REMAP | 0x01);   /* 0xA1 */

    /* COM output scan direction: 0xC8 = scan from COM[N-1] to COM[0].
     * Combined with the segment remap above, this gives normal
     * (non-flipped) orientation on standard modules. */
    INIT_CMD1(SSD1306_CMD_SET_COM_SCAN_DIR | 0x08); /* 0xC8 */

    /* COM pins hardware configuration.
     * 0xDA 0x12 = "alternative COM pin config, no COM remap"
     * This value is hardware-dependent — 128x64 displays always use 0x12.
     * 128x32 displays need 0x02. Wrong value = only half the display lights up. */
    INIT_CMD2(SSD1306_CMD_SET_COM_PINS, 0x12);

    /* Contrast: full brightness during normal operation */
    INIT_CMD2(SSD1306_CMD_SET_CONTRAST, 0xCF);

    /* Pre-charge period: Phase 1 = 1 clock, Phase 2 = 15 clocks (0xF1).
     * These values come directly from the datasheet example.
     * Too short → dim display; too long → bright but laggy. */
    INIT_CMD2(SSD1306_CMD_SET_PRECHARGE, 0xF1);

    /* VCOMH deselect level: 0x40 = 0.77 × VCC.
     * Controls the voltage threshold for "off" pixels.
     * Higher value = better contrast but more power consumption. */
    INIT_CMD2(SSD1306_CMD_SET_VCOM_DESEL, 0x40);

    /* Show GRAM content (not the all-on test mode) */
    INIT_CMD1(SSD1306_CMD_NORMAL_DISPLAY);

    /* Clear the framebuffer, then push it so display starts blank */
    ssd1306_clear();
    err = ssd1306_display(i2c_port, i2c_addr);
    if (err != I2C_OK) return err;

    /* Finally, turn the display on */
    INIT_CMD1(SSD1306_CMD_DISPLAY_ON);

    return I2C_OK;
}

#undef INIT_CMD1
#undef INIT_CMD2

/* =========================================================
 * ssd1306_clear — zero the local framebuffer
 * ========================================================= */
void ssd1306_clear(void)
{
    memset(s_framebuf, 0x00, SSD1306_BUF_SIZE);
}

/* =========================================================
 * ssd1306_display — send the entire framebuffer over I2C
 *
 * We use horizontal addressing mode, so we set the column
 * and page pointers to (0,0) then blast all 1024 bytes.
 *
 * Each I2C transaction carries 1 control byte + 31 data bytes = 32 bytes
 * total, limited by the ESP32 TX FIFO depth (32 slots, 1 used by address).
 * ========================================================= */
i2c_err_t ssd1306_display(int i2c_port, uint8_t i2c_addr)
{
    i2c_err_t err;

    /* Reset the display's internal write pointer to column 0, page 0 */
    uint8_t col_cmd[4] = {
        SSD1306_CTRL_CMD,
        SSD1306_CMD_SET_COL_ADDR,  0, SSD1306_WIDTH - 1
    };
    err = i2c_write(i2c_port, i2c_addr, col_cmd, 4, true);
    if (err != I2C_OK) return err;

    uint8_t page_cmd[4] = {
        SSD1306_CTRL_CMD,
        SSD1306_CMD_SET_PAGE_ADDR, 0, SSD1306_PAGES - 1
    };
    err = i2c_write(i2c_port, i2c_addr, page_cmd, 4, true);
    if (err != I2C_OK) return err;

    /* Send framebuffer in 30-byte pixel chunks.
     * i2c_write() payload limit = 31 bytes (FIFO=32, minus 1 for I2C address byte).
     * Each call payload = 1 control byte (0x40) + 30 pixel bytes = 31 bytes total.
     * 1024 bytes / 30 = 35 transactions (last one shorter). */
    uint8_t chunk[31];
    chunk[0] = SSD1306_CTRL_DATA;  /* 0x40 = "what follows is pixel data" */

    size_t offset = 0;
    while (offset < SSD1306_BUF_SIZE) {
        size_t chunk_size = SSD1306_BUF_SIZE - offset;
        if (chunk_size > 30) chunk_size = 30;

        memcpy(&chunk[1], &s_framebuf[offset], chunk_size);
        err = i2c_write(i2c_port, i2c_addr, chunk, chunk_size + 1, true);
        if (err != I2C_OK) return err;

        offset += chunk_size;
    }

    return I2C_OK;
}

/* =========================================================
 * ssd1306_draw_pixel — set/clear one pixel in the framebuffer
 *
 * Memory layout reminder:
 *   page   = y / 8         (which horizontal band of 8 rows)
 *   bit    = y % 8         (which row within the page)
 *   index  = page * 128 + x
 *
 * So pixel (x=10, y=20) is in page 2, bit 4, byte index 266.
 * ========================================================= */
void ssd1306_draw_pixel(int x, int y, uint8_t color)
{
    if (x < 0 || x >= SSD1306_WIDTH || y < 0 || y >= SSD1306_HEIGHT)
        return;  /* silently ignore out-of-bounds — no crash on the MCU */

    int page  = y / 8;
    int bit   = y % 8;
    int index = page * SSD1306_WIDTH + x;

    if (color)
        s_framebuf[index] |=  (1 << bit);
    else
        s_framebuf[index] &= ~(1 << bit);
}

/* =========================================================
 * ssd1306_draw_char — render one character at (x, y)
 *
 * Each character is 5 columns × 8 rows, plus 1 column of
 * spacing on the right = 6 pixels wide total.
 * ========================================================= */
int ssd1306_draw_char(int x, int y, char c, uint8_t color)
{
    unsigned char uc = (unsigned char)c;  /* avoid signed-char UB in comparisons */
    if (uc < 0x20 || uc > 0x7E)
        uc = '?';

    const uint8_t *glyph = font5x8[uc - 0x20];

    for (int col = 0; col < 5; col++) {
        uint8_t column_bits = glyph[col];
        for (int row = 0; row < 8; row++) {
            if (column_bits & (1 << row))
                ssd1306_draw_pixel(x + col, y + row, color);
            else
                ssd1306_draw_pixel(x + col, y + row, 0);  /* clear background */
        }
    }
    /* Column 5 is always blank (character spacing) */
    for (int row = 0; row < 8; row++)
        ssd1306_draw_pixel(x + 5, y + row, 0);

    return x + 6;  /* next character position */
}

/* =========================================================
 * ssd1306_draw_string — draw a null-terminated string
 * ========================================================= */
void ssd1306_draw_string(int x, int y, const char *str, uint8_t color)
{
    int cx = x;
    while (*str) {
        if (cx + 6 > SSD1306_WIDTH) {
            cx = 0;
            y += 8;  /* move down one character row */
        }
        if (y + 8 > SSD1306_HEIGHT)
            break;  /* no more room vertically */
        cx = ssd1306_draw_char(cx, y, *str++, color);
    }
}

/* =========================================================
 * ssd1306_draw_line — Bresenham's line algorithm
 *
 * Classic algorithm from 1962, still the standard for
 * rasterising lines on pixel displays with no floating point.
 * Uses only integer addition — perfect for microcontrollers. */
void ssd1306_draw_line(int x0, int y0, int x1, int y1, uint8_t color)
{
    int dx =  (x1 > x0) ? (x1 - x0) : (x0 - x1);
    int dy = -((y1 > y0) ? (y1 - y0) : (y0 - y1));
    int sx = (x0 < x1) ? 1 : -1;
    int sy = (y0 < y1) ? 1 : -1;
    int err = dx + dy;

    while (1) {
        ssd1306_draw_pixel(x0, y0, color);
        if (x0 == x1 && y0 == y1) break;
        int e2 = 2 * err;
        if (e2 >= dy) { err += dy; x0 += sx; }
        if (e2 <= dx) { err += dx; y0 += sy; }
    }
}

/* =========================================================
 * ssd1306_draw_rect — axis-aligned rectangle outline
 * ========================================================= */
void ssd1306_draw_rect(int x, int y, int w, int h, uint8_t color)
{
    ssd1306_draw_line(x,         y,         x + w - 1, y,         color); /* top */
    ssd1306_draw_line(x,         y + h - 1, x + w - 1, y + h - 1, color); /* bottom */
    ssd1306_draw_line(x,         y,         x,          y + h - 1, color); /* left */
    ssd1306_draw_line(x + w - 1, y,         x + w - 1, y + h - 1, color); /* right */
}

/* =========================================================
 * ssd1306_fill_rect — filled rectangle
 * ========================================================= */
void ssd1306_fill_rect(int x, int y, int w, int h, uint8_t color)
{
    for (int row = y; row < y + h; row++)
        ssd1306_draw_line(x, row, x + w - 1, row, color);
}
