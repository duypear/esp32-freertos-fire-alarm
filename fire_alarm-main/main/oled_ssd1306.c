#include "oled_ssd1306.h"
#include <string.h>
#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "driver/i2c.h"

static uint8_t s_buf[OLED_WIDTH * OLED_HEIGHT / 8];

static esp_err_t oled_cmd(uint8_t cmd) {
    uint8_t buf[2] = {0x00, cmd};
    return i2c_master_write_to_device(I2C_MASTER_NUM, OLED_ADDR, buf, sizeof(buf), pdMS_TO_TICKS(50));
}

esp_err_t oled_init_driver(void) {
    i2c_config_t i2c_conf = {
        .mode = I2C_MODE_MASTER,
        .sda_io_num = PIN_OLED_SDA,
        .sda_pullup_en = GPIO_PULLUP_ENABLE,
        .scl_io_num = PIN_OLED_SCL,
        .scl_pullup_en = GPIO_PULLUP_ENABLE,
        .master.clk_speed = I2C_MASTER_FREQ_HZ,
    };
    esp_err_t err = i2c_param_config(I2C_MASTER_NUM, &i2c_conf);
    if (err != ESP_OK) return err;
    err = i2c_driver_install(I2C_MASTER_NUM, i2c_conf.mode, 0, 0, 0);
    if (err != ESP_OK) return err;

    /* SSD1306 initialization sequence */
    oled_cmd(0xAE);
    oled_cmd(0xD5); oled_cmd(0x80);
    oled_cmd(0xA8); oled_cmd(0x3F);
    oled_cmd(0xD3); oled_cmd(0x00);
    oled_cmd(0x40);
    oled_cmd(0x8D); oled_cmd(0x14);
    oled_cmd(0x20); oled_cmd(0x00);
    oled_cmd(0xA1);
    oled_cmd(0xC8);
    oled_cmd(0xDA); oled_cmd(0x12);
    oled_cmd(0x81); oled_cmd(0xCF);
    oled_cmd(0xD9); oled_cmd(0xF1);
    oled_cmd(0xDB); oled_cmd(0x40);
    oled_cmd(0xA4);
    oled_cmd(0xA6);
    oled_cmd(0xAF);
    return ESP_OK;
}

static void oled_clear(void) {
    memset(s_buf, 0, sizeof(s_buf));
}

static void oled_set_pixel(int x, int y, uint8_t color) {
    if (x < 0 || x >= OLED_WIDTH || y < 0 || y >= OLED_HEIGHT) return;
    if (color) s_buf[x + (y / 8) * OLED_WIDTH] |= (1 << (y % 8));
    else       s_buf[x + (y / 8) * OLED_WIDTH] &= ~(1 << (y % 8));
}

static void oled_draw_rect(int x, int y, int w, int h, uint8_t color, bool fill) {
    for (int i = 0; i < w; i++) {
        for (int j = 0; j < h; j++) {
            if (fill || i == 0 || i == w - 1 || j == 0 || j == h - 1) {
                oled_set_pixel(x + i, y + j, color);
            }
        }
    }
}

static void get_glyph_5x7(char c, uint8_t rows[7]) {
    if (c >= 'a' && c <= 'z') {
        c = (char)(c - 'a' + 'A');
    }
    switch (c) {
        case 'A': { uint8_t r[7] = {0x0E, 0x11, 0x11, 0x1F, 0x11, 0x11, 0x11}; memcpy(rows, r, 7); break; }
        case 'B': { uint8_t r[7] = {0x1E, 0x11, 0x11, 0x1E, 0x11, 0x11, 0x1E}; memcpy(rows, r, 7); break; }
        case 'C': { uint8_t r[7] = {0x0E, 0x11, 0x10, 0x10, 0x10, 0x11, 0x0E}; memcpy(rows, r, 7); break; }
        case 'D': { uint8_t r[7] = {0x1E, 0x11, 0x11, 0x11, 0x11, 0x11, 0x1E}; memcpy(rows, r, 7); break; }
        case 'E': { uint8_t r[7] = {0x1F, 0x10, 0x10, 0x1E, 0x10, 0x10, 0x1F}; memcpy(rows, r, 7); break; }
        case 'F': { uint8_t r[7] = {0x1F, 0x10, 0x10, 0x1E, 0x10, 0x10, 0x10}; memcpy(rows, r, 7); break; }
        case 'G': { uint8_t r[7] = {0x0E, 0x11, 0x10, 0x13, 0x11, 0x11, 0x0F}; memcpy(rows, r, 7); break; }
        case 'H': { uint8_t r[7] = {0x11, 0x11, 0x11, 0x1F, 0x11, 0x11, 0x11}; memcpy(rows, r, 7); break; }
        case 'I': { uint8_t r[7] = {0x0E, 0x04, 0x04, 0x04, 0x04, 0x04, 0x0E}; memcpy(rows, r, 7); break; }
        case 'J': { uint8_t r[7] = {0x07, 0x02, 0x02, 0x02, 0x12, 0x12, 0x0C}; memcpy(rows, r, 7); break; }
        case 'K': { uint8_t r[7] = {0x11, 0x12, 0x14, 0x18, 0x14, 0x12, 0x11}; memcpy(rows, r, 7); break; }
        case 'L': { uint8_t r[7] = {0x10, 0x10, 0x10, 0x10, 0x10, 0x10, 0x1F}; memcpy(rows, r, 7); break; }
        case 'M': { uint8_t r[7] = {0x11, 0x1B, 0x15, 0x15, 0x11, 0x11, 0x11}; memcpy(rows, r, 7); break; }
        case 'N': { uint8_t r[7] = {0x11, 0x19, 0x15, 0x13, 0x11, 0x11, 0x11}; memcpy(rows, r, 7); break; }
        case 'O': { uint8_t r[7] = {0x0E, 0x11, 0x11, 0x11, 0x11, 0x11, 0x0E}; memcpy(rows, r, 7); break; }
        case 'P': { uint8_t r[7] = {0x1E, 0x11, 0x11, 0x1E, 0x10, 0x10, 0x10}; memcpy(rows, r, 7); break; }
        case 'Q': { uint8_t r[7] = {0x0E, 0x11, 0x11, 0x11, 0x15, 0x12, 0x0D}; memcpy(rows, r, 7); break; }
        case 'R': { uint8_t r[7] = {0x1E, 0x11, 0x11, 0x1E, 0x14, 0x12, 0x11}; memcpy(rows, r, 7); break; }
        case 'S': { uint8_t r[7] = {0x0E, 0x11, 0x10, 0x0E, 0x01, 0x11, 0x0E}; memcpy(rows, r, 7); break; }
        case 'T': { uint8_t r[7] = {0x1F, 0x04, 0x04, 0x04, 0x04, 0x04, 0x04}; memcpy(rows, r, 7); break; }
        case 'U': { uint8_t r[7] = {0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x0E}; memcpy(rows, r, 7); break; }
        case 'V': { uint8_t r[7] = {0x11, 0x11, 0x11, 0x11, 0x11, 0x0A, 0x04}; memcpy(rows, r, 7); break; }
        case 'W': { uint8_t r[7] = {0x11, 0x11, 0x11, 0x15, 0x15, 0x1B, 0x11}; memcpy(rows, r, 7); break; }
        case 'X': { uint8_t r[7] = {0x11, 0x11, 0x0A, 0x04, 0x0A, 0x11, 0x11}; memcpy(rows, r, 7); break; }
        case 'Y': { uint8_t r[7] = {0x11, 0x11, 0x0A, 0x04, 0x04, 0x04, 0x04}; memcpy(rows, r, 7); break; }
        case 'Z': { uint8_t r[7] = {0x1F, 0x01, 0x02, 0x04, 0x08, 0x10, 0x1F}; memcpy(rows, r, 7); break; }
        case '0': { uint8_t r[7] = {0x0E, 0x11, 0x13, 0x15, 0x19, 0x11, 0x0E}; memcpy(rows, r, 7); break; }
        case '1': { uint8_t r[7] = {0x04, 0x0C, 0x04, 0x04, 0x04, 0x04, 0x0E}; memcpy(rows, r, 7); break; }
        case '2': { uint8_t r[7] = {0x0E, 0x11, 0x01, 0x02, 0x04, 0x08, 0x1F}; memcpy(rows, r, 7); break; }
        case '3': { uint8_t r[7] = {0x1E, 0x01, 0x01, 0x0E, 0x01, 0x01, 0x1E}; memcpy(rows, r, 7); break; }
        case '4': { uint8_t r[7] = {0x02, 0x06, 0x0A, 0x12, 0x1F, 0x02, 0x02}; memcpy(rows, r, 7); break; }
        case '5': { uint8_t r[7] = {0x1F, 0x10, 0x10, 0x1E, 0x01, 0x01, 0x1E}; memcpy(rows, r, 7); break; }
        case '6': { uint8_t r[7] = {0x0E, 0x10, 0x10, 0x1E, 0x11, 0x11, 0x0E}; memcpy(rows, r, 7); break; }
        case '7': { uint8_t r[7] = {0x1F, 0x01, 0x02, 0x04, 0x08, 0x08, 0x08}; memcpy(rows, r, 7); break; }
        case '8': { uint8_t r[7] = {0x0E, 0x11, 0x11, 0x0E, 0x11, 0x11, 0x0E}; memcpy(rows, r, 7); break; }
        case '9': { uint8_t r[7] = {0x0E, 0x11, 0x11, 0x0F, 0x01, 0x01, 0x0E}; memcpy(rows, r, 7); break; }
        case ':': { uint8_t r[7] = {0x00, 0x0C, 0x0C, 0x00, 0x0C, 0x0C, 0x00}; memcpy(rows, r, 7); break; }
        case '!': { uint8_t r[7] = {0x04, 0x04, 0x04, 0x04, 0x04, 0x00, 0x04}; memcpy(rows, r, 7); break; }
        case '[': { uint8_t r[7] = {0x0E, 0x08, 0x08, 0x08, 0x08, 0x08, 0x0E}; memcpy(rows, r, 7); break; }
        case ']': { uint8_t r[7] = {0x0E, 0x02, 0x02, 0x02, 0x02, 0x02, 0x0E}; memcpy(rows, r, 7); break; }
        case '(': { uint8_t r[7] = {0x02, 0x04, 0x08, 0x08, 0x08, 0x04, 0x02}; memcpy(rows, r, 7); break; }
        case ')': { uint8_t r[7] = {0x08, 0x04, 0x02, 0x02, 0x02, 0x04, 0x08}; memcpy(rows, r, 7); break; }
        case '|': { uint8_t r[7] = {0x04, 0x04, 0x04, 0x04, 0x04, 0x04, 0x04}; memcpy(rows, r, 7); break; }
        case '-': { uint8_t r[7] = {0x00, 0x00, 0x00, 0x1F, 0x00, 0x00, 0x00}; memcpy(rows, r, 7); break; }
        case '+': { uint8_t r[7] = {0x00, 0x04, 0x04, 0x1F, 0x04, 0x04, 0x00}; memcpy(rows, r, 7); break; }
        case '/': { uint8_t r[7] = {0x01, 0x02, 0x02, 0x04, 0x08, 0x08, 0x10}; memcpy(rows, r, 7); break; }
        case '%': { uint8_t r[7] = {0x19, 0x1A, 0x02, 0x04, 0x08, 0x0B, 0x13}; memcpy(rows, r, 7); break; }
        case '.': { uint8_t r[7] = {0x00, 0x00, 0x00, 0x00, 0x00, 0x0C, 0x0C}; memcpy(rows, r, 7); break; }
        case '=': { uint8_t r[7] = {0x00, 0x00, 0x1F, 0x00, 0x1F, 0x00, 0x00}; memcpy(rows, r, 7); break; }
        default:  { memset(rows, 0, 7); break; }
    }
}

static void oled_draw_char(int x, int y, char c) {
    uint8_t rows[7] = {0};
    get_glyph_5x7(c, rows);
    for (int r = 0; r < 7; r++) {
        for (int col = 0; col < 5; col++) {
            if ((rows[r] >> (4 - col)) & 1) {
                oled_set_pixel(x + col, y + r, 1);
            }
        }
    }
}

static void oled_draw_str(int x, int y, const char *str) {
    while (*str) {
        oled_draw_char(x, y, *str);
        x += 6;
        str++;
    }
}

static void oled_refresh(void) {
    oled_cmd(0x21); oled_cmd(0); oled_cmd(127);
    oled_cmd(0x22); oled_cmd(0); oled_cmd(7);
    for (int p = 0; p < 8; p++) {
        uint8_t packet[129];
        packet[0] = 0x40;
        memcpy(&packet[1], &s_buf[p * 128], 128);
        i2c_master_write_to_device(I2C_MASTER_NUM, OLED_ADDR, packet, sizeof(packet), pdMS_TO_TICKS(50));
    }
}

static const char *sens_name(SensitivityMode_t mode) {
    switch (mode) {
        case SENS_HIGH: return "HIGH";
        case SENS_LOW:  return "LOW";
        default:        return "NORM";
    }
}

static const char *evt_code_name(uint8_t code) {
    switch (code) {
        case EVT_CODE_FIRE:   return "FIRE ";
        case EVT_CODE_GAS:    return "GAS  ";
        case EVT_CODE_TEMP:   return "TEMP ";
        case EVT_CODE_RISE:   return "RISE ";
        case EVT_CODE_FAULT:  return "FAULT";
        case EVT_CODE_MANUAL: return "MANUL";
        default:              return "NONE ";
    }
}

void oled_render_state(const SystemState_t *state) {
    char line[32];
    oled_clear();
    oled_draw_rect(0, 0, 128, 64, 1, false);

    if (state->level == LEVEL_FIRE_EMERGENCY) {
        oled_draw_rect(2, 2, 124, 60, 1, false);
        oled_draw_str(30, 7, "FIRE ALERT!");
        oled_draw_rect(8, 17, 112, 1, 1, true);

        if (state->flame_active) {
            oled_draw_str(16, 22, "FLAME DETECTED!");
        } else {
            oled_draw_str(12, 22, "GAS + TEMP HIGH!");
        }

        snprintf(line, sizeof(line), "T:%2dC  GAS:%4d", state->temperature, state->gas_avg);
        oled_draw_str(10, 35, line);

        oled_draw_str(12, 48, "HOLD BTN1: RESET");

    } else if (state->level == LEVEL_MANUAL_EMERGENCY) {
        oled_draw_rect(2, 2, 124, 60, 1, false);
        oled_draw_str(12, 7, "MANUAL EMERGENCY!");
        oled_draw_rect(8, 17, 112, 1, 1, true);
        oled_draw_str(12, 26, "FIRE ALARM ACTIVE");
        oled_draw_str(12, 42, "HOLD BTN1: RESET");

    } else if (state->level == LEVEL_WARNING) {
        oled_draw_rect(2, 2, 124, 60, 1, false);
        oled_draw_str(18, 7, "HAZARD WARNING!");
        oled_draw_rect(8, 17, 112, 1, 1, true);

        if (state->hazard_bits & BIT_GAS_HIGH) {
            oled_draw_str(16, 22, "HIGH GAS / SMOKE");
        } else if (state->hazard_bits & BIT_TEMP_RISE) {
            oled_draw_str(14, 22, "RAPID TEMP RISE!");
        } else {
            oled_draw_str(16, 22, "HIGH TEMPERATURE");
        }

        snprintf(line, sizeof(line), "T:%2dC H:%2d%% G:%4d",
                 state->temperature, state->humidity, state->gas_avg);
        oled_draw_str(6, 35, line);

        oled_draw_str(14, 48, "CHECK ENVIRONMENT!");

    } else if (state->level == LEVEL_FAULT) {
        oled_draw_rect(2, 2, 124, 60, 1, false);
        oled_draw_str(22, 7, "SENSOR FAULT!");
        oled_draw_rect(8, 17, 112, 1, 1, true);
        oled_draw_str(14, 26, "DHT22 READ ERROR");
        oled_draw_str(12, 42, "CHECK GPIO 1 WIRE");

    } else {
        /* LEVEL_SAFE: 3 Pages cycled by Button 2 (GPIO 10) */
        if (state->oled_page == 0) {
            if (state->calibrating) {
                oled_draw_str(8, 7, "CALIBRATING [P1/3]");
            } else {
                oled_draw_str(8, 7, "SYS: SAFE  [P1/3]");
            }
            oled_draw_rect(8, 17, 112, 1, 1, true);

            snprintf(line, sizeof(line), "T:%2dC H:%2d%% S:%s",
                     state->temperature, state->humidity, sens_name(state->sensitivity));
            oled_draw_str(6, 24, line);

            snprintf(line, sizeof(line), "G:%4d BASE:%4d", state->gas_avg, state->gas_baseline);
            oled_draw_str(6, 36, line);

            oled_draw_rect(10, 49, 108, 8, 1, false);
            int bar_w = (state->gas_avg * 104) / 4095;
            if (bar_w > 104) bar_w = 104;
            if (bar_w > 0) oled_draw_rect(12, 51, bar_w, 4, 1, true);

        } else if (state->oled_page == 1) {
            oled_draw_str(8, 7, "DIAGNOSTIC [P2/3]");
            oled_draw_rect(8, 17, 112, 1, 1, true);

            snprintf(line, sizeof(line), "F:%d G:%d T:%d R:%d E:%d",
                     (state->hazard_bits & BIT_FIRE) ? 1 : 0,
                     (state->hazard_bits & BIT_GAS_HIGH) ? 1 : 0,
                     (state->hazard_bits & BIT_TEMP_HIGH) ? 1 : 0,
                     (state->hazard_bits & BIT_TEMP_RISE) ? 1 : 0,
                     (state->hazard_bits & BIT_SENSOR_FAULT) ? 1 : 0);
            oled_draw_str(6, 24, line);

            snprintf(line, sizeof(line), "SENS:%-4s BASE:%4d",
                     sens_name(state->sensitivity), state->gas_baseline);
            oled_draw_str(6, 36, line);

            snprintf(line, sizeof(line), "MAX T:%2dC  G:%4d",
                     state->max_temp, state->max_gas);
            oled_draw_str(6, 48, line);

        } else {
            oled_draw_str(8, 7, "EVENT LOG  [P3/3]");
            oled_draw_rect(8, 17, 112, 1, 1, true);

            snprintf(line, sizeof(line), "FIRE:%2lu   WARN:%2lu",
                     (unsigned long)state->fire_count,
                     (unsigned long)state->warning_count);
            oled_draw_str(8, 22, line);

            if (state->log_count == 0) {
                oled_draw_str(16, 38, "NO RECORDED EVENTS");
            } else {
                int show = (state->log_count > 2) ? 2 : state->log_count;
                for (int i = 0; i < show; i++) {
                    snprintf(line, sizeof(line), "%d.%s VAL:%4d",
                             i + 1,
                             evt_code_name(state->logs[i].code),
                             (int)state->logs[i].value);
                    oled_draw_str(8, 35 + i * 12, line);
                }
            }
        }
    }

    oled_refresh();
}
