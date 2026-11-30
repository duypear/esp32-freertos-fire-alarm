#ifndef OLED_SSD1306_H
#define OLED_SSD1306_H

#include "config.h"
#include "esp_err.h"

/* Initialize I2C master and SSD1306 OLED display (owned by OLED Gatekeeper Task) */
esp_err_t oled_init_driver(void);

/* Render multi-page English dashboard from SystemState_t snapshot */
void oled_render_state(const SystemState_t *state);

#endif // OLED_SSD1306_H
