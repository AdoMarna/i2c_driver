#ifndef SSD1306_H
#define SSD1306_H

/* =========================================================
 * ssd1306.h — SSD1306 OLED driver, no library at all
 *
 * The SSD1306 is a 128x64 pixel monochrome OLED controller
 * commonly found on small display modules (0.96", 1.3").
 * It communicates over I2C or SPI — we use I2C here.
 *
 * The display memory is organised as 8 horizontal "pages",
 * each page being 8 pixels tall × 128 pixels wide.
 * So the framebuffer is 128 * 8 = 1024 bytes.
 *
 * To draw anything you:
 *   1. Modify bytes in a local framebuffer (one bit = one pixel)
 *   2. Send the entire buffer to the display via I2C
 *
 * Reference: SSD1306 Datasheet rev 1.1 (Solomon Systech)
 * ========================================================= */

#include <stdint.h>
#include <stdbool.h>
#include "i2c_master.h"

/* --- Display geometry --- */
#define SSD1306_WIDTH      128
#define SSD1306_HEIGHT     64
#define SSD1306_PAGES      (SSD1306_HEIGHT / 8)  /* 8 pages of 8 rows each */
#define SSD1306_BUF_SIZE   (SSD1306_WIDTH * SSD1306_PAGES)  /* 1024 bytes */

/* --- Default I2C address ---
 * The SSD1306 module has one address pin (SA0).
 * SA0 = GND → address 0x3C
 * SA0 = VCC → address 0x3D
 * Most cheap modules have SA0 tied to GND. */
#define SSD1306_I2C_ADDR   0x3C

/* --- Control byte sent before command or data ---
 * The SSD1306 I2C protocol expects a "control byte" before
 * every byte or stream of bytes. The control byte tells the
 * chip whether what follows is a command or display data:
 *   0x00 → next byte(s) are command bytes
 *   0x40 → next byte(s) are data bytes (go into GRAM) */
#define SSD1306_CTRL_CMD   0x00
#define SSD1306_CTRL_DATA  0x40

/* --- SSD1306 command set (subset we actually use) ---
 * These are not register addresses — they are command bytes
 * sent over I2C after the control byte 0x00. */
#define SSD1306_CMD_DISPLAY_OFF       0xAE  /* Turn display off (sleep) */
#define SSD1306_CMD_DISPLAY_ON        0xAF  /* Turn display on */
#define SSD1306_CMD_SET_CONTRAST      0x81  /* Next byte = contrast 0x00..0xFF */
#define SSD1306_CMD_ENTIRE_DISPLAY_ON 0xA5  /* Force all pixels on (test mode) */
#define SSD1306_CMD_NORMAL_DISPLAY    0xA4  /* Show GRAM content (normal) */
#define SSD1306_CMD_INVERT_DISPLAY    0xA7  /* Invert pixel colors */
#define SSD1306_CMD_SET_MEM_MODE      0x20  /* Next byte = addressing mode */
#define SSD1306_CMD_MEM_MODE_HORIZ    0x00  /* Horizontal addressing */
#define SSD1306_CMD_MEM_MODE_VERT     0x01  /* Vertical addressing */
#define SSD1306_CMD_MEM_MODE_PAGE     0x02  /* Page addressing (default) */
#define SSD1306_CMD_SET_COL_ADDR      0x21  /* Set column address range */
#define SSD1306_CMD_SET_PAGE_ADDR     0x22  /* Set page address range */
#define SSD1306_CMD_SET_START_LINE    0x40  /* Set display start line (0..63) */
#define SSD1306_CMD_SET_SEG_REMAP     0xA0  /* 0xA0=normal, 0xA1=mirrored */
#define SSD1306_CMD_SET_MUX_RATIO     0xA8  /* Next byte = MUX ratio (63 for 64px) */
#define SSD1306_CMD_SET_COM_SCAN_DIR  0xC0  /* 0xC0=normal, 0xC8=flipped vertically */
#define SSD1306_CMD_SET_DISP_OFFSET   0xD3  /* Next byte = vertical display offset */
#define SSD1306_CMD_SET_COM_PINS      0xDA  /* Next byte = COM pin config (hardware) */
#define SSD1306_CMD_SET_CLK_DIV       0xD5  /* Next byte = oscillator freq + divider */
#define SSD1306_CMD_SET_PRECHARGE     0xD9  /* Next byte = pre-charge period */
#define SSD1306_CMD_SET_VCOM_DESEL    0xDB  /* Next byte = VCOMH deselect level */
#define SSD1306_CMD_CHARGE_PUMP       0x8D  /* Next byte = charge pump setting */
#define SSD1306_CMD_CHARGE_PUMP_ON    0x14  /* Enable internal charge pump (3.3V boards) */
#define SSD1306_CMD_NOP               0xE3  /* No operation */

/* =========================================================
 * Public API
 * ========================================================= */

/*
 * ssd1306_init — power-on and configure the display
 * Sends the required initialisation sequence (about 25 commands).
 * The display shows nothing until you call ssd1306_display().
 */
i2c_err_t ssd1306_init(int i2c_port, uint8_t i2c_addr);

/* Clear the local framebuffer (all pixels off) */
void ssd1306_clear(void);

/*
 * ssd1306_display — push local framebuffer to display hardware
 * Call this after every drawing operation to make changes visible.
 */
i2c_err_t ssd1306_display(int i2c_port, uint8_t i2c_addr);

/*
 * ssd1306_draw_pixel — set or clear one pixel in the framebuffer
 * x: 0..127, y: 0..63
 * color: 1 = pixel on, 0 = pixel off
 */
void ssd1306_draw_pixel(int x, int y, uint8_t color);

/*
 * ssd1306_draw_char — draw one ASCII character at (x, y)
 * Uses a built-in 5x8 pixel font.
 * Returns the x coordinate after the character (for chaining).
 */
int ssd1306_draw_char(int x, int y, char c, uint8_t color);

/*
 * ssd1306_draw_string — draw a null-terminated string at (x, y)
 * Characters wrap to next line if they reach the right edge.
 */
void ssd1306_draw_string(int x, int y, const char *str, uint8_t color);

/*
 * ssd1306_draw_line — Bresenham line between two points
 */
void ssd1306_draw_line(int x0, int y0, int x1, int y1, uint8_t color);

/*
 * ssd1306_draw_rect — draw an axis-aligned rectangle (outline only)
 */
void ssd1306_draw_rect(int x, int y, int w, int h, uint8_t color);

/*
 * ssd1306_fill_rect — draw a filled rectangle
 */
void ssd1306_fill_rect(int x, int y, int w, int h, uint8_t color);

#endif /* SSD1306_H */
