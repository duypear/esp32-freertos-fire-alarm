#include "dht22.h"
#include "config.h"
#include "driver/gpio.h"
#include "esp_rom_sys.h"
#include "freertos/FreeRTOS.h"
#include "freertos/portmacro.h"

/* Spinlock for Critical Section (Chapter 8 - protects 1-Wire microsecond timing) */
static portMUX_TYPE s_dht_mux = portMUX_INITIALIZER_UNLOCKED;

bool dht22_read(int *temp_out, int *humi_out) {
    uint8_t data[5] = {0};

    /* Start signal (1.2ms LOW) stays OUTSIDE critical section to minimize interrupt latency */
    gpio_set_direction(PIN_DHT22, GPIO_MODE_OUTPUT);
    gpio_set_level(PIN_DHT22, 0);
    esp_rom_delay_us(1200);

    /* Enter Critical Section only for the timing-sensitive 40-bit capture (~3.5-4ms) */
    portENTER_CRITICAL(&s_dht_mux);

    gpio_set_level(PIN_DHT22, 1);
    esp_rom_delay_us(30);
    gpio_set_direction(PIN_DHT22, GPIO_MODE_INPUT);

    int timeout = 0;
    while (gpio_get_level(PIN_DHT22) == 1) {
        if (++timeout > 100) { portEXIT_CRITICAL(&s_dht_mux); return false; }
        esp_rom_delay_us(1);
    }
    timeout = 0;
    while (gpio_get_level(PIN_DHT22) == 0) {
        if (++timeout > 100) { portEXIT_CRITICAL(&s_dht_mux); return false; }
        esp_rom_delay_us(1);
    }
    timeout = 0;
    while (gpio_get_level(PIN_DHT22) == 1) {
        if (++timeout > 100) { portEXIT_CRITICAL(&s_dht_mux); return false; }
        esp_rom_delay_us(1);
    }

    for (int i = 0; i < 40; i++) {
        timeout = 0;
        while (gpio_get_level(PIN_DHT22) == 0) {
            if (++timeout > 100) { portEXIT_CRITICAL(&s_dht_mux); return false; }
            esp_rom_delay_us(1);
        }
        esp_rom_delay_us(35);
        if (gpio_get_level(PIN_DHT22) == 1) {
            data[i / 8] |= (1 << (7 - (i % 8)));
        }
        timeout = 0;
        while (gpio_get_level(PIN_DHT22) == 1) {
            if (++timeout > 100) break;
            esp_rom_delay_us(1);
        }
    }

    portEXIT_CRITICAL(&s_dht_mux);

    /* Verify checksum outside critical section */
    if (data[4] == ((data[0] + data[1] + data[2] + data[3]) & 0xFF)) {
        *humi_out = ((data[0] << 8) | data[1]) / 10;
        *temp_out = (((data[2] & 0x7F) << 8) | data[3]) / 10;
        if (data[2] & 0x80) {
            *temp_out = -(*temp_out);
        }
        return true;
    }
    return false;
}
