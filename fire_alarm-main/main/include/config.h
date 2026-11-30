#ifndef CONFIG_H
#define CONFIG_H

#include <stdbool.h>
#include <stdint.h>
#include "driver/gpio.h"
#include "driver/i2c.h"
#include "esp_adc/adc_oneshot.h"

/* =========================================================================
 * HARDWARE PINOUT (9 Devices <-> 9 GPIOs on ESP32-C3)
 * ========================================================================= */
#define PIN_MQ135_ADC_CHAN      ADC_CHANNEL_0   // GPIO 0  (ADC1_CH0, 12-bit)
#define PIN_DHT22               GPIO_NUM_1      // GPIO 1  (1-Wire Bidirectional)
#define PIN_FLAME_DO            GPIO_NUM_2      // GPIO 2  (Input + ISR ANYEDGE, 0=Fire)
#define PIN_BUZZER              GPIO_NUM_3      // GPIO 3  (Output, 1=ON, 0=OFF)
#define PIN_OLED_SDA            GPIO_NUM_4      // GPIO 4  (I2C Master SDA)
#define PIN_OLED_SCL            GPIO_NUM_5      // GPIO 5  (I2C Master SCL)
#define PIN_LED_ALARM           GPIO_NUM_6      // GPIO 6  (Output, Red Alarm LED)
#define PIN_LED_SAFE            GPIO_NUM_18     // GPIO 18 (Output, Green Safe LED)
#define PIN_BTN_MUTE            GPIO_NUM_7      // GPIO 7  (Btn1: Manual Alarm / Hold Reset)
#define PIN_BTN_MENU            GPIO_NUM_10     // GPIO 10 (Btn2: OLED Page / Context Menu)

/* =========================================================================
 * I2C & OLED SSD1306 CONFIGURATION
 * ========================================================================= */
#define I2C_MASTER_NUM          I2C_NUM_0
#define I2C_MASTER_FREQ_HZ      100000
#define OLED_WIDTH              128
#define OLED_HEIGHT             64
#define OLED_ADDR               0x3C
#define OLED_PAGE_COUNT         3

/* =========================================================================
 * FILTERING, HYSTERESIS & CALIBRATION PARAMETERS
 * ========================================================================= */
#define MQ135_AVG_WINDOW        5
#define MQ135_CAL_SAMPLES       15              // 15 * 200ms = 3s baseline calibration
#define MQ135_HYSTERESIS        250
#define TEMP_HYSTERESIS         3
#define DHT22_FAULT_LIMIT       3               // 3 consecutive read failures -> fault
#define DHT22_RISE_WINDOW       5               // 5 * 2s = 10s rate-of-rise window
#define EVENT_LOG_MAX           3

/* =========================================================================
 * REAL-TIME TIMING PARAMETERS (ms)
 * ========================================================================= */
#define MQ135_SAMPLE_PERIOD_MS  200
#define DHT22_SAMPLE_PERIOD_MS  2000
#define FLAME_CONFIRM_DELAY_MS  50
#define BTN_LONG_PRESS_MS       1500
#define BTN_DEBOUNCE_LOCK_MS    200

/* Software Timer half-periods (toggle rates) */
#define LED_PERIOD_SAFE_MS      500             // 1 Hz blink
#define LED_PERIOD_FAULT_MS     1000            // 0.5 Hz slow trouble blink
#define LED_PERIOD_WARNING_MS   250             // 2 Hz blink
#define LED_PERIOD_FIRE_MS      100             // 5 Hz blink
#define BUZZER_FAULT_PERIOD_MS  1200            // Slow maintenance beep
#define BUZZER_WARN_PERIOD_MS   350             // Medium warning beep
#define BUZZER_FIRE_PERIOD_MS   100             // Rapid urgent fire alarm (5 Hz)

/* =========================================================================
 * FREERTOS TASK PRIORITIES (ESP32-C3 Single-Core RISC-V)
 * Note: Tmr Svc (Timer Daemon) = Priority 3 in sdkconfig
 * ========================================================================= */
#define PRIO_FLAME_HANDLER      6
#define PRIO_BUTTON_HANDLER     5
#define PRIO_SAFETY_CONTROLLER  4
#define PRIO_SENSOR_READERS     2
#define PRIO_OLED_GATEKEEPER    1

/* =========================================================================
 * EVENT GROUP BITS (Chapter 9 - Multi-Sensor Fusion & System Flags)
 * ========================================================================= */
#define BIT_FIRE                (1U << 0)
#define BIT_GAS_HIGH            (1U << 1)
#define BIT_TEMP_HIGH           (1U << 2)
#define BIT_TEMP_RISE           (1U << 3)
#define BIT_SENSOR_FAULT        (1U << 4)
#define BIT_MANUAL_ALARM        (1U << 5)
#define BITS_ALL_ALERTS         (BIT_FIRE | BIT_GAS_HIGH | BIT_TEMP_HIGH | BIT_TEMP_RISE | BIT_SENSOR_FAULT | BIT_MANUAL_ALARM)

/* =========================================================================
 * TASK NOTIFICATION BITMASK FOR 2 BUTTONS (Chapter 10)
 * ========================================================================= */
#define NOTIFY_BIT_BTN_MUTE     (1U << 0)       // GPIO 7
#define NOTIFY_BIT_BTN_MENU     (1U << 1)       // GPIO 10

/* =========================================================================
 * SYSTEM ENUMS & STRUCTURED DATA TYPES
 * ========================================================================= */
typedef enum {
    SENS_NORMAL = 0,
    SENS_HIGH,
    SENS_LOW
} SensitivityMode_t;

typedef enum {
    LEVEL_SAFE = 0,
    LEVEL_FAULT,            // DHT22 read failure
    LEVEL_WARNING,          // Gas high OR Temp high OR Rapid temp rise
    LEVEL_FIRE_EMERGENCY,   // Flame detected OR (Gas high AND Temp high/rise)
    LEVEL_MANUAL_EMERGENCY  // Latched manual fire alarm (hold BTN1 to reset)
} AlarmLevel_t;

typedef enum {
    EVT_CODE_NONE = 0,
    EVT_CODE_FIRE,
    EVT_CODE_GAS,
    EVT_CODE_TEMP,
    EVT_CODE_RISE,
    EVT_CODE_FAULT,
    EVT_CODE_MANUAL
} EventCode_t;

typedef struct {
    uint8_t code;           // EventCode_t
    int16_t value;          // Peak gas or temp when triggered
} EventRecord_t;

typedef enum {
    MSG_MQ135_DATA = 0,
    MSG_DHT22_DATA,
    MSG_FLAME_UPDATE,
    MSG_BUTTON_ACTION
} MainMsgType_t;

typedef struct {
    MainMsgType_t type;
    int           temperature;
    int           humidity;
    int           temp_rise;
    bool          dht_fault;
    int           gas_avg;
    int           gas_baseline;
    bool          calibrating;
    uint32_t      timestamp_ms;
} MainEventMsg_t;

/* Shared System State (Protected by xStateMutex - Chapter 8) */
typedef struct {
    AlarmLevel_t      level;
    SensitivityMode_t sensitivity;
    int               temperature;
    int               humidity;
    int               gas_avg;
    int               gas_baseline;
    bool              calibrating;
    int               max_temp;
    int               max_gas;
    uint32_t          fire_count;
    uint32_t          warning_count;
    bool              flame_active;
    uint32_t          hazard_bits;
    uint8_t           oled_page;            // 0: Live, 1: Diagnostics, 2: Event Log
    uint8_t           log_count;
    EventRecord_t     logs[EVENT_LOG_MAX];  // Newest at index 0
} SystemState_t;

#endif // CONFIG_H
