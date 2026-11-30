#ifndef FLAME_H
#define FLAME_H

#include <stdbool.h>
#include "driver/gpio.h"
#include "esp_err.h"

/* Initialize Flame Sensor GPIO (Input with Pull-up & ANYEDGE Interrupt) */
esp_err_t flame_sensor_init(gpio_isr_t isr_handler, void *arg);

/* Returns true if flame is detected (Active LOW: GPIO == 0) */
bool flame_sensor_is_detected(void);

/* Enable / Disable GPIO interrupt (used to prevent interrupt storms) */
esp_err_t flame_sensor_intr_enable(void);
esp_err_t flame_sensor_intr_disable(void);

#endif // FLAME_H
