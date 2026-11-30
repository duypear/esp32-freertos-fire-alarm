#include "flame.h"
#include "config.h"
#include "driver/gpio.h"

esp_err_t flame_sensor_init(gpio_isr_t isr_handler, void *arg) {
    gpio_config_t io_conf = {
        .pin_bit_mask = (1ULL << PIN_FLAME_DO),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_ANYEDGE
    };
    esp_err_t err = gpio_config(&io_conf);
    if (err != ESP_OK) {
        return err;
    }

    if (isr_handler != NULL) {
        err = gpio_isr_handler_add(PIN_FLAME_DO, isr_handler, arg);
    }
    return err;
}

bool flame_sensor_is_detected(void) {
    return (gpio_get_level(PIN_FLAME_DO) == 0);
}

esp_err_t flame_sensor_intr_enable(void) {
    return gpio_intr_enable(PIN_FLAME_DO);
}

esp_err_t flame_sensor_intr_disable(void) {
    return gpio_intr_disable(PIN_FLAME_DO);
}
