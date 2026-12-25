#include <stdio.h>
#include <string.h>
#include "pico/stdlib.h"
#include "hardware/gpio.h"
#include "hardware/pwm.h"
#include "hardware/spi.h"
#include "bsp/board_api.h"
#include "Common.h"
#include "lcd_st7789.h"

// External hooks from hog_host_demo.c / main.c
extern void ble_get_status_snapshot(ST_BLE_STATUS_SNAP *out_snap);
extern volatile bool g_ble_cmd_status;
extern volatile bool g_ble_cmd_clear_bonds;

//--------------------------------------------------------------------+
// Compact 5x7 ASCII font (characters 0x20..0x7E)
// Each glyph has 5 columns, LSB = top pixel.
//--------------------------------------------------------------------+
static const uint8_t font5x7[95][5] = {
    {0x00,0x00,0x00,0x00,0x00}, // ' '
    {0x00,0x00,0x5F,0x00,0x00}, // '!'
    {0x00,0x07,0x00,0x07,0x00}, // '"'
    {0x14,0x7F,0x14,0x7F,0x14}, // '#'
    {0x24,0x2A,0x7F,0x2A,0x12}, // '$'
    {0x23,0x13,0x08,0x64,0x62}, // '%'
    {0x36,0x49,0x55,0x22,0x50}, // '&'
    {0x00,0x05,0x03,0x00,0x00}, // '\''
    {0x00,0x1C,0x22,0x41,0x00}, // '('
    {0x00,0x41,0x22,0x1C,0x00}, // ')'
    {0x08,0x2A,0x1C,0x2A,0x08}, // '*'
    {0x08,0x08,0x3E,0x08,0x08}, // '+'
    {0x00,0x50,0x30,0x00,0x00}, // ','
    {0x08,0x08,0x08,0x08,0x08}, // '-'
    {0x00,0x60,0x60,0x00,0x00}, // '.'
    {0x20,0x10,0x08,0x04,0x02}, // '/'
    {0x3E,0x51,0x49,0x45,0x3E}, // '0'
    {0x00,0x42,0x7F,0x40,0x00}, // '1'
    {0x42,0x61,0x51,0x49,0x46}, // '2'
    {0x21,0x41,0x45,0x4B,0x31}, // '3'
    {0x18,0x14,0x12,0x7F,0x10}, // '4'
    {0x27,0x45,0x45,0x45,0x39}, // '5'
    {0x3C,0x4A,0x49,0x49,0x30}, // '6'
    {0x01,0x71,0x09,0x05,0x03}, // '7'
    {0x36,0x49,0x49,0x49,0x36}, // '8'
    {0x06,0x49,0x49,0x29,0x1E}, // '9'
    {0x00,0x36,0x36,0x00,0x00}, // ':'
    {0x00,0x56,0x36,0x00,0x00}, // ';'
    {0x00,0x08,0x14,0x22,0x41}, // '<'
    {0x14,0x14,0x14,0x14,0x14}, // '='
    {0x41,0x22,0x14,0x08,0x00}, // '>'
    {0x02,0x01,0x51,0x09,0x06}, // '?'
    {0x32,0x49,0x79,0x41,0x3E}, // '@'
    {0x7E,0x11,0x11,0x11,0x7E}, // 'A'
    {0x7F,0x49,0x49,0x49,0x36}, // 'B'
    {0x3E,0x41,0x41,0x41,0x22}, // 'C'
    {0x7F,0x41,0x41,0x22,0x1C}, // 'D'
    {0x7F,0x49,0x49,0x49,0x41}, // 'E'
    {0x7F,0x09,0x09,0x09,0x01}, // 'F'
    {0x3E,0x41,0x41,0x51,0x32}, // 'G'
    {0x7F,0x08,0x08,0x08,0x7F}, // 'H'
    {0x00,0x41,0x7F,0x41,0x00}, // 'I'
    {0x20,0x40,0x41,0x3F,0x01}, // 'J'
    {0x7F,0x08,0x14,0x22,0x41}, // 'K'
    {0x7F,0x40,0x40,0x40,0x40}, // 'L'
    {0x7F,0x02,0x04,0x02,0x7F}, // 'M'
    {0x7F,0x04,0x08,0x10,0x7F}, // 'N'
    {0x3E,0x41,0x41,0x41,0x3E}, // 'O'
    {0x7F,0x09,0x09,0x09,0x06}, // 'P'
    {0x3E,0x41,0x51,0x21,0x5E}, // 'Q'
    {0x7F,0x09,0x19,0x29,0x46}, // 'R'
    {0x46,0x49,0x49,0x49,0x31}, // 'S'
    {0x01,0x01,0x7F,0x01,0x01}, // 'T'
    {0x3F,0x40,0x40,0x40,0x3F}, // 'U'
    {0x1F,0x20,0x40,0x20,0x1F}, // 'V'
    {0x7F,0x20,0x18,0x20,0x7F}, // 'W'
    {0x63,0x14,0x08,0x14,0x63}, // 'X'
    {0x03,0x04,0x78,0x04,0x03}, // 'Y'
    {0x61,0x51,0x49,0x45,0x43}, // 'Z'
    {0x00,0x00,0x7F,0x41,0x41}, // '['
    {0x02,0x04,0x08,0x10,0x20}, // '\\'
    {0x41,0x41,0x7F,0x00,0x00}, // ']'
    {0x04,0x02,0x01,0x02,0x04}, // '^'
    {0x40,0x40,0x40,0x40,0x40}, // '_'
    {0x00,0x01,0x02,0x04,0x00}, // '`'
    {0x20,0x54,0x54,0x54,0x78}, // 'a'
    {0x7F,0x48,0x44,0x44,0x38}, // 'b'
    {0x38,0x44,0x44,0x44,0x20}, // 'c'
    {0x38,0x44,0x44,0x48,0x7F}, // 'd'
    {0x38,0x54,0x54,0x54,0x18}, // 'e'
    {0x08,0x7E,0x09,0x01,0x02}, // 'f'
    {0x08,0x14,0x54,0x54,0x3C}, // 'g'
    {0x7F,0x08,0x04,0x04,0x78}, // 'h'
    {0x00,0x44,0x7D,0x40,0x00}, // 'i'
    {0x20,0x40,0x44,0x3D,0x00}, // 'j'
    {0x00,0x7F,0x10,0x28,0x44}, // 'k'
    {0x00,0x41,0x7F,0x40,0x00}, // 'l'
    {0x7C,0x04,0x18,0x04,0x78}, // 'm'
    {0x7C,0x08,0x04,0x04,0x78}, // 'n'
    {0x38,0x44,0x44,0x44,0x38}, // 'o'
    {0x7C,0x14,0x14,0x14,0x08}, // 'p'
    {0x08,0x14,0x14,0x18,0x7C}, // 'q'
    {0x7C,0x08,0x04,0x04,0x08}, // 'r'
    {0x48,0x54,0x54,0x54,0x20}, // 's'
    {0x04,0x3F,0x44,0x40,0x20}, // 't'
    {0x3C,0x40,0x40,0x20,0x7C}, // 'u'
    {0x1C,0x20,0x40,0x20,0x1C}, // 'v'
    {0x3C,0x40,0x30,0x40,0x3C}, // 'w'
    {0x44,0x28,0x10,0x28,0x44}, // 'x'
    {0x0C,0x50,0x50,0x50,0x3C}, // 'y'
    {0x44,0x64,0x54,0x4C,0x44}, // 'z'
    {0x00,0x08,0x36,0x41,0x00}, // '{'
    {0x00,0x00,0x7F,0x00,0x00}, // '|'
    {0x00,0x41,0x36,0x08,0x00}, // '}'
    {0x08,0x08,0x2A,0x1C,0x08}, // '~'
};

//--------------------------------------------------------------------+
// ST7789VW low-level SPI1 helpers
//--------------------------------------------------------------------+
static uint lcd_pwm_slice = 0;
static uint8_t lcd_row_buf[LCD_WIDTH * 2];
static uint8_t lcd_glyph_buf[12 * 16 * 2];

static inline void lcd_cs_select(void)   { gpio_put(LCD_PIN_CS, 0); }
static inline void lcd_cs_deselect(void) { gpio_put(LCD_PIN_CS, 1); }

static void lcd_send_cmd(uint8_t cmd)
{
    gpio_put(LCD_PIN_DC, 0);
    lcd_cs_select();
    spi_write_blocking(LCD_SPI_PORT, &cmd, 1);
    lcd_cs_deselect();
}

static void lcd_send_data_byte(uint8_t data)
{
    gpio_put(LCD_PIN_DC, 1);
    lcd_cs_select();
    spi_write_blocking(LCD_SPI_PORT, &data, 1);
    lcd_cs_deselect();
}

static void lcd_set_window(uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1)
{
    uint8_t buf[4];

    lcd_send_cmd(0x2A); // CASET
    buf[0] = (uint8_t)(x0 >> 8);
    buf[1] = (uint8_t)(x0 & 0xFF);
    buf[2] = (uint8_t)(x1 >> 8);
    buf[3] = (uint8_t)(x1 & 0xFF);
    gpio_put(LCD_PIN_DC, 1);
    lcd_cs_select();
    spi_write_blocking(LCD_SPI_PORT, buf, 4);
    lcd_cs_deselect();

    lcd_send_cmd(0x2B); // RASET
    buf[0] = (uint8_t)(y0 >> 8);
    buf[1] = (uint8_t)(y0 & 0xFF);
    buf[2] = (uint8_t)(y1 >> 8);
    buf[3] = (uint8_t)(y1 & 0xFF);
    gpio_put(LCD_PIN_DC, 1);
    lcd_cs_select();
    spi_write_blocking(LCD_SPI_PORT, buf, 4);
    lcd_cs_deselect();

    lcd_send_cmd(0x2C); // RAMWR
}

static void lcd_fill_rect(uint16_t x, uint16_t y, uint16_t w, uint16_t h, uint16_t color)
{
    if (w == 0 || h == 0 || x >= LCD_WIDTH || y >= LCD_HEIGHT) return;
    if (x + w > LCD_WIDTH)  w = LCD_WIDTH - x;
    if (y + h > LCD_HEIGHT) h = LCD_HEIGHT - y;

    uint8_t hi = (uint8_t)(color >> 8);
    uint8_t lo = (uint8_t)(color & 0xFF);
    for (uint16_t i = 0; i < w; i++) {
        lcd_row_buf[i * 2]     = hi;
        lcd_row_buf[i * 2 + 1] = lo;
    }

    lcd_set_window(x, y, (uint16_t)(x + w - 1), (uint16_t)(y + h - 1));
    gpio_put(LCD_PIN_DC, 1);
    lcd_cs_select();
    for (uint16_t row = 0; row < h; row++) {
        spi_write_blocking(LCD_SPI_PORT, lcd_row_buf, (size_t)w * 2);
    }
    lcd_cs_deselect();
}

static void lcd_draw_rect_outline(uint16_t x, uint16_t y, uint16_t w, uint16_t h, uint16_t color)
{
    lcd_fill_rect(x, y, w, 1, color);
    lcd_fill_rect(x, (uint16_t)(y + h - 1), w, 1, color);
    lcd_fill_rect(x, y, 1, h, color);
    lcd_fill_rect((uint16_t)(x + w - 1), y, 1, h, color);
}

static void lcd_draw_char(uint16_t x, uint16_t y, char c, uint16_t fg, uint16_t bg, uint8_t scale)
{
    if (scale != 1 && scale != 2) scale = 1;
    uint16_t cw = (uint16_t)(6 * scale);
    uint16_t ch = (uint16_t)(8 * scale);
    if (x + cw > LCD_WIDTH || y + ch > LCD_HEIGHT) return;

    if (c < 0x20 || c > 0x7E) c = '?';
    const uint8_t *glyph = font5x7[c - 0x20];

    uint8_t fg_hi = (uint8_t)(fg >> 8), fg_lo = (uint8_t)(fg & 0xFF);
    uint8_t bg_hi = (uint8_t)(bg >> 8), bg_lo = (uint8_t)(bg & 0xFF);

    for (uint8_t row = 0; row < 8; row++) {
        for (uint8_t sy = 0; sy < scale; sy++) {
            uint16_t py = (uint16_t)(row * scale + sy);
            for (uint8_t col = 0; col < 6; col++) {
                bool on = (col < 5 && row < 7) && ((glyph[col] >> row) & 0x01);
                uint8_t hi = on ? fg_hi : bg_hi;
                uint8_t lo = on ? fg_lo : bg_lo;
                for (uint8_t sx = 0; sx < scale; sx++) {
                    uint16_t px = (uint16_t)(col * scale + sx);
                    uint32_t idx = ((uint32_t)py * cw + px) * 2;
                    lcd_glyph_buf[idx]     = hi;
                    lcd_glyph_buf[idx + 1] = lo;
                }
            }
        }
    }

    lcd_set_window(x, y, (uint16_t)(x + cw - 1), (uint16_t)(y + ch - 1));
    gpio_put(LCD_PIN_DC, 1);
    lcd_cs_select();
    spi_write_blocking(LCD_SPI_PORT, lcd_glyph_buf, (size_t)cw * ch * 2);
    lcd_cs_deselect();
}

static void lcd_draw_text(uint16_t x, uint16_t y, const char *s, uint16_t fg, uint16_t bg, uint8_t scale)
{
    uint16_t step = (uint16_t)(6 * scale);
    while (*s && x + step <= LCD_WIDTH) {
        lcd_draw_char(x, y, *s++, fg, bg, scale);
        x = (uint16_t)(x + step);
    }
}

static void lcd_draw_text_padded(uint16_t x, uint16_t y, const char *s, uint8_t max_chars, uint16_t fg, uint16_t bg, uint8_t scale)
{
    uint16_t step = (uint16_t)(6 * scale);
    uint8_t i = 0;
    while (i < max_chars && x + step <= LCD_WIDTH) {
        char c = (*s) ? *s++ : ' ';
        lcd_draw_char(x, y, c, fg, bg, scale);
        x = (uint16_t)(x + step);
        i++;
    }
}

static void lcd_set_backlight(uint8_t percent)
{
    if (percent > 100) percent = 100;
    pwm_set_chan_level(lcd_pwm_slice, PWM_CHAN_B, percent);
}

static void lcd_init_panel(void)
{
    // Initialize SPI1 at 31.25 MHz
    spi_init(LCD_SPI_PORT, LCD_SPI_BAUDRATE);
    spi_set_format(LCD_SPI_PORT, 8, SPI_CPOL_0, SPI_CPHA_0, SPI_MSB_FIRST);
    gpio_set_function(LCD_PIN_CLK, GPIO_FUNC_SPI);
    gpio_set_function(LCD_PIN_DIN, GPIO_FUNC_SPI);

    // Control pins
    gpio_init(LCD_PIN_CS);  gpio_set_dir(LCD_PIN_CS, GPIO_OUT);  lcd_cs_deselect();
    gpio_init(LCD_PIN_DC);  gpio_set_dir(LCD_PIN_DC, GPIO_OUT);  gpio_put(LCD_PIN_DC, 0);
    gpio_init(LCD_PIN_RST); gpio_set_dir(LCD_PIN_RST, GPIO_OUT); gpio_put(LCD_PIN_RST, 1);

    // Backlight PWM (GP13 -> slice 6 chan B)
    gpio_set_function(LCD_PIN_BL, GPIO_FUNC_PWM);
    lcd_pwm_slice = pwm_gpio_to_slice_num(LCD_PIN_BL);
    pwm_set_wrap(lcd_pwm_slice, 100);
    pwm_set_chan_level(lcd_pwm_slice, PWM_CHAN_B, 0);
    pwm_set_enabled(lcd_pwm_slice, true);

    // Hardware reset
    gpio_put(LCD_PIN_RST, 1); sleep_ms(10);
    gpio_put(LCD_PIN_RST, 0); sleep_ms(20);
    gpio_put(LCD_PIN_RST, 1); sleep_ms(50);

    // Waveshare Pico-LCD-1.3 ST7789VW horizontal (0x70) init sequence
    lcd_send_cmd(0x36); lcd_send_data_byte(0x70); // MADCTL: landscape
    lcd_send_cmd(0x3A); lcd_send_data_byte(0x05); // COLMOD: RGB565

    lcd_send_cmd(0xB2);
    lcd_send_data_byte(0x0C); lcd_send_data_byte(0x0C); lcd_send_data_byte(0x00);
    lcd_send_data_byte(0x33); lcd_send_data_byte(0x33);

    lcd_send_cmd(0xB7); lcd_send_data_byte(0x35);
    lcd_send_cmd(0xBB); lcd_send_data_byte(0x19);
    lcd_send_cmd(0xC0); lcd_send_data_byte(0x2C);
    lcd_send_cmd(0xC2); lcd_send_data_byte(0x01);
    lcd_send_cmd(0xC3); lcd_send_data_byte(0x12);
    lcd_send_cmd(0xC4); lcd_send_data_byte(0x20);
    lcd_send_cmd(0xC6); lcd_send_data_byte(0x0F);
    lcd_send_cmd(0xD0); lcd_send_data_byte(0xA4); lcd_send_data_byte(0xA1);

    lcd_send_cmd(0xE0);
    lcd_send_data_byte(0xD0); lcd_send_data_byte(0x04); lcd_send_data_byte(0x0D);
    lcd_send_data_byte(0x11); lcd_send_data_byte(0x13); lcd_send_data_byte(0x2B);
    lcd_send_data_byte(0x3F); lcd_send_data_byte(0x54); lcd_send_data_byte(0x4C);
    lcd_send_data_byte(0x18); lcd_send_data_byte(0x0D); lcd_send_data_byte(0x0B);
    lcd_send_data_byte(0x1F); lcd_send_data_byte(0x23);

    lcd_send_cmd(0xE1);
    lcd_send_data_byte(0xD0); lcd_send_data_byte(0x04); lcd_send_data_byte(0x0C);
    lcd_send_data_byte(0x11); lcd_send_data_byte(0x13); lcd_send_data_byte(0x2C);
    lcd_send_data_byte(0x3F); lcd_send_data_byte(0x44); lcd_send_data_byte(0x51);
    lcd_send_data_byte(0x2F); lcd_send_data_byte(0x1F); lcd_send_data_byte(0x1F);
    lcd_send_data_byte(0x20); lcd_send_data_byte(0x23);

    lcd_send_cmd(0x21); // Display inversion on
    lcd_send_cmd(0x11); // Sleep out
    sleep_ms(120);
    lcd_send_cmd(0x29); // Display on

    lcd_fill_rect(0, 0, LCD_WIDTH, LCD_HEIGHT, LCD_COL_BG);
    lcd_set_backlight(100);
}

//--------------------------------------------------------------------+
// UI state & rendering
//--------------------------------------------------------------------+
typedef enum {
    UI_PAGE_STATUS = 0,
    UI_PAGE_LOGS
} ui_page_t;

static ui_page_t ui_page = UI_PAGE_STATUS;
static bool      ui_need_full_redraw = true;
static uint8_t   ui_bl_idx = 0;
static const uint8_t ui_bl_levels[3] = {100, 25, 0};
static uint8_t   ui_log_scroll = 0;
static uint32_t  ui_last_draw_ms = 0;
static uint32_t  ui_last_log_seq = 0xFFFFFFFFu;
static uint32_t  ui_banner_until_ms = 0;
static char      ui_banner_text[24];
static uint16_t  ui_banner_color = LCD_COL_RED;

static ST_BLE_STATUS_SNAP ui_last_snap;
static bool ui_last_usb_mounted = false;

static const uint8_t ui_input_pins[] = {
    LCD_KEY_A, LCD_KEY_B, LCD_KEY_X, LCD_KEY_Y,
    LCD_JOY_UP, LCD_JOY_DOWN, LCD_JOY_LEFT, LCD_JOY_RIGHT, LCD_JOY_CTRL
};

static uint32_t ui_read_buttons(void)
{
    uint32_t mask = 0;
    for (size_t i = 0; i < sizeof(ui_input_pins); i++) {
        if (!gpio_get(ui_input_pins[i])) {
            mask |= (1u << i);
        }
    }
    return mask;
}

static const char *slot_state_name(uint8_t state, bool active, bool scanning)
{
    if (!active) return scanning ? "SCANNING" : "IDLE";
    switch (state) {
        case 1:  return "CONNECT";
        case 2:  return "PAIRING";
        case 3:  return "HIDS";
        case 4:  return "READY";
        default: return "IDLE";
    }
}

static uint16_t slot_state_color(uint8_t state, bool active, bool scanning)
{
    if (!active) return scanning ? LCD_COL_CYAN : LCD_COL_MUTED;
    switch (state) {
        case 4:  return LCD_COL_GREEN;
        case 1:
        case 2:
        case 3:  return LCD_COL_AMBER;
        default: return LCD_COL_MUTED;
    }
}

static void fmt_mac(char out[18], const uint8_t mac[6])
{
    snprintf(out, 18, "%02X:%02X:%02X:%02X:%02X:%02X",
             mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
}

static void draw_footer(void)
{
    lcd_fill_rect(0, 218, LCD_WIDTH, 22, LCD_COL_HEADER);
    lcd_fill_rect(0, 217, LCD_WIDTH, 1, LCD_COL_BORDER);
    if (ui_page == UI_PAGE_STATUS) {
        lcd_draw_text(6, 225, "A:STAT B:LOG X:BL HOLD Y:CLR", LCD_COL_MUTED, LCD_COL_HEADER, 1);
    } else {
        lcd_draw_text(6, 225, "A:STAT B:LOG U/D:SCR Y*:CLR", LCD_COL_MUTED, LCD_COL_HEADER, 1);
    }
}

static void draw_slot_card(uint8_t idx, uint16_t y, const ST_BLE_SLOT_INFO *s, bool scanning)
{
    char line[40];
    char mac[18];

    const char *st_name = slot_state_name(s->state, s->active, scanning);
    uint16_t st_col = slot_state_color(s->state, s->active, scanning);

    lcd_fill_rect(6, y, 228, 72, LCD_COL_CARD);
    lcd_draw_rect_outline(6, y, 228, 72, (s->state == 4 && s->active) ? LCD_COL_GREEN : LCD_COL_BORDER);

    // Status dot
    lcd_fill_rect(14, (uint16_t)(y + 10), 10, 10, st_col);

    // Title + state
    snprintf(line, sizeof(line), "S%u:%-8s", idx, st_name);
    lcd_draw_text_padded(30, (uint16_t)(y + 7), line, 11, st_col, LCD_COL_CARD, 2);

    // MAC / Bond row
    if (s->active) {
        fmt_mac(mac, s->addr);
        snprintf(line, sizeof(line), "MAC : %s", mac);
        lcd_draw_text_padded(14, (uint16_t)(y + 30), line, 36, LCD_COL_TEXT, LCD_COL_CARD, 1);
    } else if (s->has_bond) {
        fmt_mac(mac, s->bond_addr);
        snprintf(line, sizeof(line), "BOND: %s", mac);
        lcd_draw_text_padded(14, (uint16_t)(y + 30), line, 36, LCD_COL_CYAN, LCD_COL_CARD, 1);
    } else {
        lcd_draw_text_padded(14, (uint16_t)(y + 30), "BOND: (empty - pair new)", 36, LCD_COL_MUTED, LCD_COL_CARD, 1);
    }

    // Details rows
    snprintf(line, sizeof(line), "DESC:%4uB  BOND:%s", s->desc_len, s->has_bond ? "YES" : "NO ");
    lcd_draw_text_padded(14, (uint16_t)(y + 44), line, 36, LCD_COL_MUTED, LCD_COL_CARD, 1);

    snprintf(line, sizeof(line), "HDL:0x%04X  CID:%u", s->con_handle, s->hids_cid);
    lcd_draw_text_padded(14, (uint16_t)(y + 56), line, 36, LCD_COL_MUTED, LCD_COL_CARD, 1);
}

static void render_status_page(const ST_BLE_STATUS_SNAP *snap, bool usb_mounted)
{
    char line[40];

    if (ui_need_full_redraw) {
        lcd_fill_rect(0, 0, LCD_WIDTH, LCD_HEIGHT, LCD_COL_BG);
        draw_footer();
    }

    // Header bar
    lcd_fill_rect(0, 0, LCD_WIDTH, 28, LCD_COL_HEADER);
    lcd_draw_text(8, 6, "BLE->HID", LCD_COL_TEXT, LCD_COL_HEADER, 2);

    snprintf(line, sizeof(line), "%u/%u", snap->ready_count, MAX_BLE_DEVICES);
    uint16_t cnt_col = (snap->ready_count >= MAX_BLE_DEVICES) ? LCD_COL_GREEN :
                       (snap->ready_count == 1) ? LCD_COL_AMBER : LCD_COL_RED;
    lcd_draw_text(132, 6, line, cnt_col, LCD_COL_HEADER, 2);

    lcd_draw_text(188, 10, usb_mounted ? "USB:OK" : "USB:--",
                  usb_mounted ? LCD_COL_GREEN : LCD_COL_MUTED, LCD_COL_HEADER, 1);
    lcd_fill_rect(0, 28, LCD_WIDTH, 1, LCD_COL_BORDER);

    // Slot cards
    draw_slot_card(0, 36, &snap->slots[0], snap->scanning);
    draw_slot_card(1, 114, &snap->slots[1], snap->scanning);

    // Live scan/adv stats bar
    lcd_fill_rect(6, 192, 228, 20, LCD_COL_HEADER);
    lcd_draw_rect_outline(6, 192, 228, 20, LCD_COL_BORDER);
    snprintf(line, sizeof(line), "SCAN:%s C:%d ADV:%lu HID:%lu",
             snap->scanning ? "ON " : "OFF",
             (int)snap->connecting_slot,
             (unsigned long)snap->adv_total,
             (unsigned long)snap->adv_hid);
    lcd_draw_text_padded(12, 198, line, 36, LCD_COL_CYAN, LCD_COL_HEADER, 1);
}

static void render_logs_page(void)
{
    static char lines[CMN_LCD_LOG_LINES][CMN_LCD_LOG_COLS + 1];
    const uint8_t visible = 19;

    if (ui_need_full_redraw) {
        lcd_fill_rect(0, 0, LCD_WIDTH, LCD_HEIGHT, LCD_COL_BG);
        draw_footer();
    }

    // Header
    lcd_fill_rect(0, 0, LCD_WIDTH, 22, LCD_COL_HEADER);
    char hdr[32];
    if (ui_log_scroll > 0) {
        snprintf(hdr, sizeof(hdr), "LIVE LOGS [-%u]", ui_log_scroll);
    } else {
        snprintf(hdr, sizeof(hdr), "LIVE LOGS");
    }
    lcd_draw_text_padded(8, 7, hdr, 28, LCD_COL_TEXT, LCD_COL_HEADER, 1);
    lcd_draw_text(182, 7, "A:BACK", LCD_COL_CYAN, LCD_COL_HEADER, 1);
    lcd_fill_rect(0, 22, LCD_WIDTH, 1, LCD_COL_BORDER);

    uint8_t n = CMN_LogCopyRecentLines(lines, visible, ui_log_scroll);
    for (uint8_t i = 0; i < visible; i++) {
        uint16_t y = (uint16_t)(26 + i * 10);
        if (i < n) {
            uint16_t col = LCD_COL_TEXT;
            if (strstr(lines[i], "READY") || strstr(lines[i], "complete")) {
                col = LCD_COL_GREEN;
            } else if (strstr(lines[i], "fail") || strstr(lines[i], "ignored") ||
                       strstr(lines[i], "timeout") || strstr(lines[i], "error") ||
                       strstr(lines[i], "Clearing")) {
                col = LCD_COL_RED;
            } else if (strncmp(lines[i], "[BLE]", 5) == 0) {
                col = LCD_COL_CYAN;
            }
            lcd_draw_text_padded(3, y, lines[i], CMN_LCD_LOG_COLS, col, LCD_COL_BG, 1);
        } else {
            lcd_draw_text_padded(3, y, "", CMN_LCD_LOG_COLS, LCD_COL_BG, LCD_COL_BG, 1);
        }
    }
}

static void render_banner(uint32_t now_ms)
{
    if ((int32_t)(ui_banner_until_ms - now_ms) <= 0) return;
    lcd_fill_rect(20, 96, 200, 44, ui_banner_color);
    lcd_draw_rect_outline(20, 96, 200, 44, LCD_COL_TEXT);
    lcd_draw_text(34, 111, ui_banner_text, LCD_COL_BLACK, ui_banner_color, 2);
}

//--------------------------------------------------------------------+
// Public API (called from Core 0)
//--------------------------------------------------------------------+
void lcd_ui_init(void)
{
    for (size_t i = 0; i < sizeof(ui_input_pins); i++) {
        gpio_init(ui_input_pins[i]);
        gpio_set_dir(ui_input_pins[i], GPIO_IN);
        gpio_pull_up(ui_input_pins[i]);
    }

    lcd_init_panel();
    memset(&ui_last_snap, 0xFF, sizeof(ui_last_snap));
    ui_need_full_redraw = true;
}

void lcd_ui_task(bool usb_mounted)
{
    static uint32_t prev_btn = 0;
    static uint32_t y_press_start_ms = 0;
    static bool y_fired = false;

    uint32_t now = board_millis();
    uint32_t btn = ui_read_buttons();
    uint32_t pressed = btn & ~prev_btn;
    prev_btn = btn;

    // Bit indices match ui_input_pins[]
    enum {
        B_A = 0, B_B, B_X, B_Y,
        B_UP, B_DOWN, B_LEFT, B_RIGHT, B_CTRL
    };

    bool force = false;

    if (pressed & ((1u << B_A) | (1u << B_LEFT))) {
        if (ui_page != UI_PAGE_STATUS) {
            ui_page = UI_PAGE_STATUS;
            ui_need_full_redraw = true;
            force = true;
        }
    }
    if (pressed & ((1u << B_B) | (1u << B_RIGHT))) {
        if (ui_page != UI_PAGE_LOGS) {
            ui_page = UI_PAGE_LOGS;
            ui_log_scroll = 0;
            ui_need_full_redraw = true;
            force = true;
        }
    }
    if (pressed & (1u << B_X)) {
        ui_bl_idx = (uint8_t)((ui_bl_idx + 1) % 3);
        lcd_set_backlight(ui_bl_levels[ui_bl_idx]);
    }
    if (pressed & (1u << B_UP)) {
        if (ui_page == UI_PAGE_LOGS && ui_log_scroll < CMN_LCD_LOG_LINES - 1) {
            ui_log_scroll++;
            force = true;
        }
    }
    if (pressed & (1u << B_DOWN)) {
        if (ui_page == UI_PAGE_LOGS && ui_log_scroll > 0) {
            ui_log_scroll--;
            force = true;
        }
    }
    if (pressed & (1u << B_CTRL)) {
        g_ble_cmd_status = true;
        ui_need_full_redraw = true;
        force = true;
    }

    // Hold Y (~1.2s) to wipe all BLE bonds safely
    if (btn & (1u << B_Y)) {
        if (y_press_start_ms == 0) {
            y_press_start_ms = now;
            y_fired = false;
        } else if (!y_fired && (now - y_press_start_ms) >= 1200) {
            y_fired = true;
            g_ble_cmd_clear_bonds = true;
            snprintf(ui_banner_text, sizeof(ui_banner_text), "BONDS CLEARED");
            ui_banner_color = LCD_COL_AMBER;
            ui_banner_until_ms = now + 1500;
            ui_need_full_redraw = true;
            force = true;
        }
    } else {
        y_press_start_ms = 0;
        y_fired = false;
    }

    // Throttle periodic refresh to ~5 Hz so USB HID polling stays snappy
    if (!force && (now - ui_last_draw_ms) < 200) {
        return;
    }

    bool banner_active = (int32_t)(ui_banner_until_ms - now) > 0;
    static bool prev_banner_active = false;
    if (prev_banner_active && !banner_active) {
        ui_need_full_redraw = true;
    }
    prev_banner_active = banner_active;

    if (ui_page == UI_PAGE_STATUS) {
        ST_BLE_STATUS_SNAP snap;
        memset(&snap, 0, sizeof(snap));
        ble_get_status_snapshot(&snap);
        if (ui_need_full_redraw || force ||
            usb_mounted != ui_last_usb_mounted ||
            memcmp(&snap, &ui_last_snap, sizeof(snap)) != 0) {
            render_status_page(&snap, usb_mounted);
            render_banner(now);
            ui_last_snap = snap;
            ui_last_usb_mounted = usb_mounted;
            ui_need_full_redraw = false;
            ui_last_draw_ms = now;
        }
    } else {
        uint32_t seq = CMN_LogGetSeq();
        if (ui_need_full_redraw || force || seq != ui_last_log_seq) {
            render_logs_page();
            render_banner(now);
            ui_last_log_seq = seq;
            ui_need_full_redraw = false;
            ui_last_draw_ms = now;
        }
    }
}
