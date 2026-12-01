#include <stdio.h>
#include <string.h>
#include <limits.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/timers.h"
#include "freertos/event_groups.h"
#include "driver/gpio.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "nvs_flash.h"
#include "nvs.h"

#include "config.h"
#include "dht22.h"
#include "mq135.h"
#include "flame.h"
#include "oled_ssd1306.h"

static const char *TAG = "FIRE_SAFETY_RTOS";
static const char *NVS_NAMESPACE = "fire_cfg";

/* =========================================================================
 * FREERTOS IPC OBJECTS & HANDLES (Chapters 4 - 10)
 * ========================================================================= */
static QueueHandle_t      xMainEventQueue   = NULL;  // Ch. 5: Structured queue
static QueueHandle_t      xOledQueue        = NULL;  // Ch. 5 & 8: Mailbox to OLED Gatekeeper
static SemaphoreHandle_t  xFlameSem         = NULL;  // Ch. 7: Binary Semaphore (Flame ISR)
static SemaphoreHandle_t  xStateMutex       = NULL;  // Ch. 8: Mutex (Priority Inheritance)
static EventGroupHandle_t xHazardEventGroup = NULL;  // Ch. 9: Multi-sensor fusion & fault flags
static TaskHandle_t       xButtonTaskHandle = NULL;  // Ch. 10: Bitmask Task Notification target

static TimerHandle_t      xTimerLed         = NULL;  // Ch. 6: Auto-reload LED cadence
static TimerHandle_t      xTimerBuzzer      = NULL;  // Ch. 6: Auto-reload Warning/Fault beep
static TimerHandle_t      xTimerDebounce    = NULL;  // Ch. 6: One-shot button lockout

/* Shared System State (Protected by xStateMutex) */
static SystemState_t s_sys_state = {
    .level         = LEVEL_SAFE,
    .sensitivity   = SENS_NORMAL,
    .temperature   = 25,
    .humidity      = 60,
    .gas_avg       = 0,
    .gas_baseline  = 1200,
    .calibrating   = true,
    .max_temp      = 25,
    .max_gas       = 0,
    .fire_count    = 0,
    .warning_count = 0,
    .flame_active  = false,
    .hazard_bits   = 0,
    .oled_page     = 0,
    .log_count     = 0
};

static volatile bool s_recal_requested = true;
static volatile bool s_led_is_safe     = true;
static bool s_led_level    = false;
static bool s_buzzer_level = false;

static inline uint32_t get_uptime_ms(void) {
    return (uint32_t)(esp_timer_get_time() / 1000ULL);
}

/* =========================================================================
 * SENSITIVITY THRESHOLD LOOKUP (NORMAL / HIGH / LOW)
 * ========================================================================= */
static void get_thresholds(SensitivityMode_t mode, int *gas_delta, int *temp_high, int *rise_thresh) {
    switch (mode) {
        case SENS_HIGH:
            *gas_delta   = 450;
            *temp_high   = 40;
            *rise_thresh = 2;
            break;
        case SENS_LOW:
            *gas_delta   = 1100;
            *temp_high   = 50;
            *rise_thresh = 4;
            break;
        default: /* SENS_NORMAL */
            *gas_delta   = 750;
            *temp_high   = 45;
            *rise_thresh = 3;
            break;
    }
}

/* =========================================================================
 * NVS FLASH PERSISTENCE (Sensitivity, Counters & Last 3 Events)
 * ========================================================================= */
static void nvs_load_state(void) {
    nvs_handle_t h;
    if (nvs_open(NVS_NAMESPACE, NVS_READONLY, &h) != ESP_OK) {
        return;
    }

    uint8_t sens = SENS_NORMAL;
    if (nvs_get_u8(h, "sens", &sens) == ESP_OK && sens <= SENS_LOW) {
        s_sys_state.sensitivity = (SensitivityMode_t)sens;
    }
    nvs_get_u32(h, "fire_cnt", &s_sys_state.fire_count);
    nvs_get_u32(h, "warn_cnt", &s_sys_state.warning_count);
    nvs_get_u8(h, "log_cnt", &s_sys_state.log_count);
    if (s_sys_state.log_count > EVENT_LOG_MAX) {
        s_sys_state.log_count = EVENT_LOG_MAX;
    }

    size_t blob_len = sizeof(s_sys_state.logs);
    nvs_get_blob(h, "logs", s_sys_state.logs, &blob_len);
    nvs_close(h);
}

static void nvs_save_state(const SystemState_t *st) {
    nvs_handle_t h;
    if (nvs_open(NVS_NAMESPACE, NVS_READWRITE, &h) != ESP_OK) {
        return;
    }
    nvs_set_u8(h, "sens", (uint8_t)st->sensitivity);
    nvs_set_u32(h, "fire_cnt", st->fire_count);
    nvs_set_u32(h, "warn_cnt", st->warning_count);
    nvs_set_u8(h, "log_cnt", st->log_count);
    nvs_set_blob(h, "logs", st->logs, sizeof(st->logs));
    nvs_commit(h);
    nvs_close(h);
}

static void push_event_record_locked(EventCode_t code, int value) {
    for (int i = EVENT_LOG_MAX - 1; i > 0; i--) {
        s_sys_state.logs[i] = s_sys_state.logs[i - 1];
    }
    s_sys_state.logs[0].code  = (uint8_t)code;
    s_sys_state.logs[0].value = (int16_t)value;
    if (s_sys_state.log_count < EVENT_LOG_MAX) {
        s_sys_state.log_count++;
    }
}

/* =========================================================================
 * HARDWARE ISRs (Ch. 7 Binary Semaphore & Ch. 10 Bitmask Task Notification)
 * ========================================================================= */
static void IRAM_ATTR flame_isr_handler(void *arg) {
    (void)arg;
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;
    xSemaphoreGiveFromISR(xFlameSem, &xHigherPriorityTaskWoken);
    portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
}

static void IRAM_ATTR btn_mute_isr_handler(void *arg) {
    (void)arg;
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;
    xTaskNotifyFromISR(xButtonTaskHandle, NOTIFY_BIT_BTN_MUTE, eSetBits, &xHigherPriorityTaskWoken);
    portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
}

static void IRAM_ATTR btn_menu_isr_handler(void *arg) {
    (void)arg;
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;
    xTaskNotifyFromISR(xButtonTaskHandle, NOTIFY_BIT_BTN_MENU, eSetBits, &xHigherPriorityTaskWoken);
    portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
}

/* =========================================================================
 * SOFTWARE TIMER CALLBACKS (Chapter 6 - Non-blocking in Tmr Svc Task)
 * ========================================================================= */
static void vLedTimerCallback(TimerHandle_t xTimer) {
    (void)xTimer;
    s_led_level = !s_led_level;
    if (s_led_is_safe) {
        gpio_set_level(PIN_LED_ALARM, 0);
        gpio_set_level(PIN_LED_SAFE, s_led_level ? 1 : 0);
    } else {
        gpio_set_level(PIN_LED_SAFE, 0);
        gpio_set_level(PIN_LED_ALARM, s_led_level ? 1 : 0);
    }
}

static void vBuzzerTimerCallback(TimerHandle_t xTimer) {
    (void)xTimer;
    s_buzzer_level = !s_buzzer_level;
    gpio_set_level(PIN_BUZZER, s_buzzer_level ? 1 : 0);
}

static void vDebounceTimerCallback(TimerHandle_t xTimer) {
    (void)xTimer;
    gpio_intr_enable(PIN_BTN_MUTE);
    gpio_intr_enable(PIN_BTN_MENU);
}

/* =========================================================================
 * ACTUATOR OUTPUT HELPER (Updates LED & Buzzer Timers Only On Transitions)
 * ========================================================================= */
static void apply_alarm_outputs(AlarmLevel_t new_level) {
    static AlarmLevel_t prev_level = (AlarmLevel_t)-1;

    if (new_level != prev_level) {
        s_led_is_safe = (new_level == LEVEL_SAFE);
        gpio_set_level(PIN_LED_SAFE, 0);
        gpio_set_level(PIN_LED_ALARM, 0);

        TickType_t led_period = pdMS_TO_TICKS(LED_PERIOD_SAFE_MS);
        if (new_level == LEVEL_FAULT) {
            led_period = pdMS_TO_TICKS(LED_PERIOD_FAULT_MS);
        } else if (new_level == LEVEL_WARNING) {
            led_period = pdMS_TO_TICKS(LED_PERIOD_WARNING_MS);
        } else if (new_level == LEVEL_FIRE_EMERGENCY || new_level == LEVEL_MANUAL_EMERGENCY) {
            led_period = pdMS_TO_TICKS(LED_PERIOD_FIRE_MS);
        }
        xTimerChangePeriod(xTimerLed, led_period, 0);

        if (new_level == LEVEL_SAFE) {
            xTimerStop(xTimerBuzzer, 0);
            s_buzzer_level = false;
            gpio_set_level(PIN_BUZZER, 0);
        } else if (new_level == LEVEL_FAULT) {
            s_buzzer_level = true;
            gpio_set_level(PIN_BUZZER, 1);
            xTimerChangePeriod(xTimerBuzzer, pdMS_TO_TICKS(BUZZER_FAULT_PERIOD_MS), 0);
        } else if (new_level == LEVEL_WARNING) {
            s_buzzer_level = true;
            gpio_set_level(PIN_BUZZER, 1);
            xTimerChangePeriod(xTimerBuzzer, pdMS_TO_TICKS(BUZZER_WARN_PERIOD_MS), 0);
        } else if (new_level == LEVEL_FIRE_EMERGENCY || new_level == LEVEL_MANUAL_EMERGENCY) {
            s_buzzer_level = true;
            gpio_set_level(PIN_BUZZER, 1);
            xTimerChangePeriod(xTimerBuzzer, pdMS_TO_TICKS(BUZZER_FIRE_PERIOD_MS), 0);
        }
        prev_level = new_level;
    }
}

/* =========================================================================
 * TASK 1 (Prio 6): FLAME DEFERRED INTERRUPT HANDLER (Chapter 7)
 * ========================================================================= */
static void Task_Flame_Handler(void *pvParameters) {
    (void)pvParameters;

    while (1) {
        if (xSemaphoreTake(xFlameSem, portMAX_DELAY) == pdTRUE) {
            flame_sensor_intr_disable();
            vTaskDelay(pdMS_TO_TICKS(FLAME_CONFIRM_DELAY_MS));

            if (flame_sensor_is_detected()) {
                /* Alarm Latching: BIT_FIRE stays latched until BTN1 is held 1.5s */
                EventBits_t prev = xEventGroupGetBits(xHazardEventGroup);
                xEventGroupSetBits(xHazardEventGroup, BIT_FIRE);
                if (!(prev & BIT_FIRE)) {
                    ESP_LOGW(TAG, "[FLAME ISR] Flame CONFIRMED on GPIO %d! Alarm LATCHED.", PIN_FLAME_DO);
                    MainEventMsg_t msg = { .type = MSG_FLAME_UPDATE, .timestamp_ms = get_uptime_ms() };
                    xQueueSendToFront(xMainEventQueue, &msg, 0);
                }
            }

            flame_sensor_intr_enable();
        }
    }
}

/* =========================================================================
 * TASK 2 (Prio 5): 2-BUTTON HANDLER VIA BITMASK TASK NOTIFICATION (Ch. 10)
 *   - BTN1 (GPIO 7) : Short = Trigger latched Manual Fire Alarm
 *                     Long (1.5s) = Reset latched Fire/Manual Alarm -> SAFE
 *   - BTN2 (GPIO 10): Short = Cycle 3 OLED Pages (P1 -> P2 -> P3)
 *                     Long (1.5s) = Context-aware (P1:Calib, P2:Sens, P3:Clear)
 * ========================================================================= */
static bool measure_long_press(gpio_num_t pin) {
    int held_ms = 0;
    while (gpio_get_level(pin) == 0 && held_ms < BTN_LONG_PRESS_MS) {
        vTaskDelay(pdMS_TO_TICKS(50));
        held_ms += 50;
    }
    return (held_ms >= BTN_LONG_PRESS_MS);
}

static void Task_Button_Handler(void *pvParameters) {
    (void)pvParameters;
    uint32_t notify_bits = 0;

    while (1) {
        if (xTaskNotifyWait(0, ULONG_MAX, &notify_bits, portMAX_DELAY) == pdTRUE) {
            bool action_taken = false;

            /* Always prioritize Emergency Button (BTN1 - GPIO 7) over Menu Button */
            if (notify_bits & NOTIFY_BIT_BTN_MUTE) {
                gpio_intr_disable(PIN_BTN_MUTE);
                vTaskDelay(pdMS_TO_TICKS(30));  // Initial settle

                if (gpio_get_level(PIN_BTN_MUTE) == 0) {
                    bool is_long = measure_long_press(PIN_BTN_MUTE);

                    if (is_long) {
                        /* Long Press BTN1 (>= 1.5s): Reset latched Fire & Manual alarms -> SAFE */
                        xEventGroupClearBits(xHazardEventGroup, BIT_FIRE | BIT_MANUAL_ALARM);
                        ESP_LOGI(TAG, "[BTN1 HOLD] Latched alarms RESET -> Returning to SAFE.");
                        /* If real flame is still physically present, re-trigger immediately */
                        if (flame_sensor_is_detected()) {
                            xSemaphoreGive(xFlameSem);
                        }
                    } else {
                        /* Short Press BTN1: Trigger latched Manual Fire Alarm (stays ON until hold) */
                        xEventGroupSetBits(xHazardEventGroup, BIT_MANUAL_ALARM);
                        ESP_LOGW(TAG, "[BTN1] MANUAL FIRE ALARM TRIGGERED! (Hold BTN1 1.5s to reset)");
                    }
                    action_taken = true;
                }
            } else if (notify_bits & NOTIFY_BIT_BTN_MENU) {
                /* Disable only BTN2 so Emergency BTN1 (GPIO 7) remains active during config */
                gpio_intr_disable(PIN_BTN_MENU);
                vTaskDelay(pdMS_TO_TICKS(30));  // Initial settle

                if (gpio_get_level(PIN_BTN_MENU) == 0) {
                    int held_ms = 0;
                    bool aborted_by_emergency = false;
                    while (gpio_get_level(PIN_BTN_MENU) == 0 && held_ms < BTN_LONG_PRESS_MS) {
                        if (gpio_get_level(PIN_BTN_MUTE) == 0) {
                            aborted_by_emergency = true;
                            ESP_LOGW(TAG, "[BTN2] Config aborted -> Emergency BTN1 pressed!");
                            break;
                        }
                        vTaskDelay(pdMS_TO_TICKS(50));
                        held_ms += 50;
                    }

                    if (!aborted_by_emergency) {
                        bool is_long = (held_ms >= BTN_LONG_PRESS_MS);
                        SystemState_t save_copy;
                        bool need_save = false;

                        if (xSemaphoreTake(xStateMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
                            if (is_long) {
                                /* Context-Aware Long Press BTN2 based on active OLED page */
                                if (s_sys_state.oled_page == 0) {
                                    /* Page 1 (LIVE): Re-calibrate MQ-135 clean-air baseline (3s) */
                                    s_recal_requested = true;
                                    s_sys_state.calibrating = true;
                                    ESP_LOGI(TAG, "[BTN2 HOLD P1] MQ-135 baseline re-calibration started.");
                                } else if (s_sys_state.oled_page == 1) {
                                    /* Page 2 (DIAGNOSTIC): Cycle Sensitivity NORM -> HIGH -> LOW */
                                    s_sys_state.sensitivity = (SensitivityMode_t)((s_sys_state.sensitivity + 1) % 3);
                                    save_copy = s_sys_state;
                                    need_save = true;
                                    ESP_LOGI(TAG, "[BTN2 HOLD P2] Sensitivity switched to %d (0=NORM,1=HIGH,2=LOW)",
                                             (int)s_sys_state.sensitivity);
                                } else {
                                    /* Page 3 (EVENT LOG): Clear history & reset alert counters */
                                    s_sys_state.fire_count    = 0;
                                    s_sys_state.warning_count = 0;
                                    s_sys_state.log_count     = 0;
                                    memset(s_sys_state.logs, 0, sizeof(s_sys_state.logs));
                                    s_sys_state.max_temp      = s_sys_state.temperature;
                                    s_sys_state.max_gas       = s_sys_state.gas_avg;
                                    save_copy = s_sys_state;
                                    need_save = true;
                                    ESP_LOGI(TAG, "[BTN2 HOLD P3] Event log & counters cleared.");
                                }
                            } else {
                                /* Short Press BTN2: Cycle OLED Pages P1 -> P2 -> P3 */
                                s_sys_state.oled_page = (uint8_t)((s_sys_state.oled_page + 1) % OLED_PAGE_COUNT);
                                ESP_LOGI(TAG, "[BTN2] Switched to OLED Page %u/3", s_sys_state.oled_page + 1);
                            }
                            xSemaphoreGive(xStateMutex);
                        }
                        if (need_save) {
                            nvs_save_state(&save_copy);
                        }
                        action_taken = true;
                    }
                }
            }

            if (action_taken) {
                MainEventMsg_t msg = { .type = MSG_BUTTON_ACTION, .timestamp_ms = get_uptime_ms() };
                xQueueSendToFront(xMainEventQueue, &msg, 0);
            }

            /* Re-enable button interrupts after debounce lockout timer */
            xTimerReset(xTimerDebounce, 0);
        }
    }
}

/* =========================================================================
 * TASK 3 (Prio 4): SAFETY CONTROLLER & SENSOR FUSION FSM (Ch. 5, 8, 9)
 * ========================================================================= */
static void Task_SafetyController(void *pvParameters) {
    (void)pvParameters;
    MainEventMsg_t msg;
    AlarmLevel_t   prev_level = LEVEL_SAFE;
    int            log_div    = 0;

    while (1) {
        if (xQueueReceive(xMainEventQueue, &msg, portMAX_DELAY) == pdTRUE) {
            /* Read active sensitivity thresholds safely */
            SensitivityMode_t sens = SENS_NORMAL;
            if (xSemaphoreTake(xStateMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
                sens = s_sys_state.sensitivity;
                xSemaphoreGive(xStateMutex);
            }
            int gas_delta = 750, temp_high = 45, rise_thresh = 3;
            get_thresholds(sens, &gas_delta, &temp_high, &rise_thresh);

            EventBits_t bits = xEventGroupGetBits(xHazardEventGroup);

            if (msg.type == MSG_MQ135_DATA && !msg.calibrating) {
                int gas_hi = msg.gas_baseline + gas_delta;
                if (gas_hi > 3800) gas_hi = 3800;
                int gas_lo = gas_hi - MQ135_HYSTERESIS;
                if (gas_lo < 200) gas_lo = 200;

                if (!(bits & BIT_GAS_HIGH) && msg.gas_avg >= gas_hi) {
                    xEventGroupSetBits(xHazardEventGroup, BIT_GAS_HIGH);
                } else if ((bits & BIT_GAS_HIGH) && msg.gas_avg <= gas_lo) {
                    xEventGroupClearBits(xHazardEventGroup, BIT_GAS_HIGH);
                }
            } else if (msg.type == MSG_DHT22_DATA) {
                if (msg.dht_fault) {
                    xEventGroupSetBits(xHazardEventGroup, BIT_SENSOR_FAULT);
                } else {
                    xEventGroupClearBits(xHazardEventGroup, BIT_SENSOR_FAULT);

                    if (!(bits & BIT_TEMP_HIGH) && msg.temperature >= temp_high) {
                        xEventGroupSetBits(xHazardEventGroup, BIT_TEMP_HIGH);
                    } else if ((bits & BIT_TEMP_HIGH) && msg.temperature <= (temp_high - TEMP_HYSTERESIS)) {
                        xEventGroupClearBits(xHazardEventGroup, BIT_TEMP_HIGH);
                    }

                    if (msg.temp_rise >= rise_thresh) {
                        xEventGroupSetBits(xHazardEventGroup, BIT_TEMP_RISE);
                    } else if (msg.temp_rise <= 1) {
                        xEventGroupClearBits(xHazardEventGroup, BIT_TEMP_RISE);
                    }
                }
            }

            /* Evaluate Multi-Sensor Fusion via Event Group */
            bits = xEventGroupGetBits(xHazardEventGroup);
            bool flame_on  = (bits & BIT_FIRE) != 0;
            bool gas_on    = (bits & BIT_GAS_HIGH) != 0;
            bool temp_on   = (bits & BIT_TEMP_HIGH) != 0;
            bool rise_on   = (bits & BIT_TEMP_RISE) != 0;
            bool fault_on  = (bits & BIT_SENSOR_FAULT) != 0;
            bool manual_on = (bits & BIT_MANUAL_ALARM) != 0;

            AlarmLevel_t new_level = LEVEL_SAFE;
            if (flame_on || (gas_on && (temp_on || rise_on))) {
                if (!flame_on) {
                    /* Latch multi-sensor fire emergency too until BTN1 hold reset */
                    xEventGroupSetBits(xHazardEventGroup, BIT_FIRE);
                    bits |= BIT_FIRE;
                }
                new_level = LEVEL_FIRE_EMERGENCY;
            } else if (manual_on) {
                new_level = LEVEL_MANUAL_EMERGENCY;
            } else if (gas_on || temp_on || rise_on) {
                new_level = LEVEL_WARNING;
            } else if (fault_on) {
                new_level = LEVEL_FAULT;
            }

            /* Update shared SystemState_t atomically under Mutex */
            SystemState_t oled_snapshot;
            bool need_nvs_save = false;

            if (xSemaphoreTake(xStateMutex, portMAX_DELAY) == pdTRUE) {
                if (msg.type == MSG_MQ135_DATA) {
                    s_sys_state.gas_avg      = msg.gas_avg;
                    s_sys_state.gas_baseline = msg.gas_baseline;
                    s_sys_state.calibrating  = msg.calibrating;
                    if (!msg.calibrating && msg.gas_avg > s_sys_state.max_gas) {
                        s_sys_state.max_gas = msg.gas_avg;
                    }
                } else if (msg.type == MSG_DHT22_DATA && !msg.dht_fault) {
                    s_sys_state.temperature = msg.temperature;
                    s_sys_state.humidity    = msg.humidity;
                    if (msg.temperature > s_sys_state.max_temp) {
                        s_sys_state.max_temp = msg.temperature;
                    }
                }

                if (new_level == LEVEL_FIRE_EMERGENCY && prev_level != LEVEL_FIRE_EMERGENCY) {
                    s_sys_state.fire_count++;
                    push_event_record_locked(EVT_CODE_FIRE, s_sys_state.gas_avg);
                    need_nvs_save = true;
                } else if (new_level == LEVEL_MANUAL_EMERGENCY && prev_level != LEVEL_MANUAL_EMERGENCY) {
                    s_sys_state.fire_count++;
                    push_event_record_locked(EVT_CODE_MANUAL, s_sys_state.temperature);
                    need_nvs_save = true;
                } else if (new_level == LEVEL_WARNING && prev_level != LEVEL_WARNING &&
                           prev_level != LEVEL_FIRE_EMERGENCY && prev_level != LEVEL_MANUAL_EMERGENCY) {
                    s_sys_state.warning_count++;
                    if (gas_on)       push_event_record_locked(EVT_CODE_GAS,  s_sys_state.gas_avg);
                    else if (rise_on) push_event_record_locked(EVT_CODE_RISE, s_sys_state.temperature);
                    else              push_event_record_locked(EVT_CODE_TEMP, s_sys_state.temperature);
                    need_nvs_save = true;
                } else if (new_level == LEVEL_FAULT && prev_level != LEVEL_FAULT) {
                    push_event_record_locked(EVT_CODE_FAULT, 0);
                    need_nvs_save = true;
                }

                s_sys_state.level        = new_level;
                s_sys_state.flame_active = flame_on;
                s_sys_state.hazard_bits  = (uint32_t)bits;

                oled_snapshot = s_sys_state;
                xSemaphoreGive(xStateMutex);
            }

            if (need_nvs_save) {
                nvs_save_state(&oled_snapshot);
            }

            apply_alarm_outputs(new_level);
            xQueueOverwrite(xOledQueue, &oled_snapshot);

            if (new_level != prev_level || (++log_div >= 10)) {
                log_div = 0;
                const char *lvl_str =
                    (new_level == LEVEL_FIRE_EMERGENCY)   ? "FIRE_EMERGENCY" :
                    (new_level == LEVEL_MANUAL_EMERGENCY) ? "MANUAL_EMERGENCY" :
                    (new_level == LEVEL_WARNING)          ? "WARNING" :
                    (new_level == LEVEL_FAULT)            ? "SENSOR_FAULT" : "SAFE";
                ESP_LOGI(TAG, "[%s] T:%2dC H:%2d%% G:%4d (Base:%4d) F:%d | BITS:0x%02lX",
                         lvl_str,
                         oled_snapshot.temperature, oled_snapshot.humidity,
                         oled_snapshot.gas_avg, oled_snapshot.gas_baseline,
                         flame_on ? 1 : 0, (unsigned long)bits);
            }

            prev_level = new_level;
        }
    }
}

/* =========================================================================
 * TASK 4 (Prio 2): MQ-135 SAMPLER (5-Sample Moving Avg + Auto Baseline)
 * ========================================================================= */
static void Task_Read_MQ135(void *pvParameters) {
    (void)pvParameters;
    TickType_t xLastWakeTime = xTaskGetTickCount();
    const TickType_t xPeriod = pdMS_TO_TICKS(MQ135_SAMPLE_PERIOD_MS);

    int samples[MQ135_AVG_WINDOW] = {0};
    int idx = 0, count = 0, sum = 0;

    int cal_count = 0, cal_sum = 0;
    int baseline  = 1200;

    while (1) {
        vTaskDelayUntil(&xLastWakeTime, xPeriod);

        int raw = mq135_read_raw();
        sum -= samples[idx];
        samples[idx] = raw;
        sum += raw;
        idx = (idx + 1) % MQ135_AVG_WINDOW;
        if (count < MQ135_AVG_WINDOW) count++;
        int avg = sum / count;

        if (s_recal_requested) {
            s_recal_requested = false;
            cal_count = MQ135_CAL_SAMPLES;
            cal_sum   = 0;
            ESP_LOGI(TAG, "[MQ135] Starting 3s clean-air baseline calibration...");
        }

        bool is_cal = false;
        if (cal_count > 0) {
            is_cal = true;
            cal_sum += raw;
            cal_count--;
            if (cal_count == 0) {
                baseline = cal_sum / MQ135_CAL_SAMPLES;
                if (baseline < 200)  baseline = 200;
                if (baseline > 2600) baseline = 2600;
                ESP_LOGI(TAG, "[MQ135] Baseline calibrated: %d", baseline);
            }
        }

        MainEventMsg_t msg = {
            .type         = MSG_MQ135_DATA,
            .gas_avg      = avg,
            .gas_baseline = baseline,
            .calibrating  = is_cal,
            .timestamp_ms = get_uptime_ms()
        };
        xQueueSend(xMainEventQueue, &msg, 0);
    }
}

/* =========================================================================
 * TASK 5 (Prio 2): DHT22 SAMPLER (Critical Section + Rate-of-Rise + Fault)
 * ========================================================================= */
static void Task_Read_DHT22(void *pvParameters) {
    (void)pvParameters;
    TickType_t xLastWakeTime = xTaskGetTickCount();
    const TickType_t xPeriod = pdMS_TO_TICKS(DHT22_SAMPLE_PERIOD_MS);

    int temp_hist[DHT22_RISE_WINDOW] = {0};
    int hist_idx = 0, hist_cnt = 0;
    int fail_streak = 0;

    while (1) {
        vTaskDelayUntil(&xLastWakeTime, xPeriod);

        int temp = 0, humi = 0;
        if (dht22_read(&temp, &humi)) {
            fail_streak = 0;

            int oldest = (hist_cnt < DHT22_RISE_WINDOW) ? temp_hist[0] : temp_hist[hist_idx];
            int rise   = (hist_cnt > 0) ? (temp - oldest) : 0;

            temp_hist[hist_idx] = temp;
            hist_idx = (hist_idx + 1) % DHT22_RISE_WINDOW;
            if (hist_cnt < DHT22_RISE_WINDOW) hist_cnt++;

            MainEventMsg_t msg = {
                .type         = MSG_DHT22_DATA,
                .temperature  = temp,
                .humidity     = humi,
                .temp_rise    = rise,
                .dht_fault    = false,
                .timestamp_ms = get_uptime_ms()
            };
            xQueueSend(xMainEventQueue, &msg, 0);
        } else {
            fail_streak++;
            if (fail_streak >= DHT22_FAULT_LIMIT) {
                MainEventMsg_t msg = {
                    .type         = MSG_DHT22_DATA,
                    .dht_fault    = true,
                    .timestamp_ms = get_uptime_ms()
                };
                xQueueSend(xMainEventQueue, &msg, 0);
            }
        }
    }
}

/* =========================================================================
 * TASK 6 (Prio 1): OLED I2C GATEKEEPER TASK (Chapter 8)
 * ========================================================================= */
static void Task_OLED_Gatekeeper(void *pvParameters) {
    (void)pvParameters;
    SystemState_t snap;

    oled_init_driver();

    if (xSemaphoreTake(xStateMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
        snap = s_sys_state;
        xSemaphoreGive(xStateMutex);
        oled_render_state(&snap);
    }

    while (1) {
        if (xQueueReceive(xOledQueue, &snap, portMAX_DELAY) == pdTRUE) {
            oled_render_state(&snap);
        }
    }
}

/* =========================================================================
 * APPLICATION ENTRY POINT
 * ========================================================================= */
void app_main(void) {
    ESP_LOGI(TAG, "Initializing Real-Time Multi-Sensor Fire & Air-Quality Safety System (2-Btn)...");

    /* 1. Initialize NVS Flash & restore saved sensitivity/logs */
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        nvs_flash_erase();
        nvs_flash_init();
    }
    nvs_load_state();

    /* 2. Configure Output GPIOs: Buzzer (GPIO 3), Red LED (GPIO 6), Green LED (GPIO 18) */
    gpio_config_t out_conf = {
        .pin_bit_mask = (1ULL << PIN_BUZZER) | (1ULL << PIN_LED_ALARM) | (1ULL << PIN_LED_SAFE),
        .mode         = GPIO_MODE_OUTPUT,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .pull_up_en   = GPIO_PULLUP_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE
    };
    gpio_config(&out_conf);
    gpio_set_level(PIN_BUZZER, 0);
    gpio_set_level(PIN_LED_ALARM, 0);
    gpio_set_level(PIN_LED_SAFE, 0);

    /* 3. Configure 2 Push Buttons (GPIO 7 & GPIO 10) with Falling-Edge Interrupts */
    gpio_config_t btn_conf = {
        .pin_bit_mask = (1ULL << PIN_BTN_MUTE) | (1ULL << PIN_BTN_MENU),
        .mode         = GPIO_MODE_INPUT,
        .pull_up_en   = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_NEGEDGE
    };
    gpio_config(&btn_conf);

    /* 4. Create FreeRTOS IPC Primitives BEFORE enabling hardware interrupts */
    xMainEventQueue   = xQueueCreate(16, sizeof(MainEventMsg_t));
    xOledQueue        = xQueueCreate(1, sizeof(SystemState_t));
    xFlameSem         = xSemaphoreCreateBinary();
    xStateMutex       = xSemaphoreCreateMutex();
    xHazardEventGroup = xEventGroupCreate();

    /* 5. Initialize MQ-135 ADC BEFORE creating sensor tasks (prevents init race) */
    mq135_init();

    /* 6. Create Software Timers (Chapter 6) */
    xTimerLed      = xTimerCreate("TmrLED",    pdMS_TO_TICKS(LED_PERIOD_SAFE_MS),    pdTRUE,  NULL, vLedTimerCallback);
    xTimerBuzzer   = xTimerCreate("TmrBuzzer", pdMS_TO_TICKS(BUZZER_WARN_PERIOD_MS), pdTRUE,  NULL, vBuzzerTimerCallback);
    xTimerDebounce = xTimerCreate("TmrDebnc",  pdMS_TO_TICKS(BTN_DEBOUNCE_LOCK_MS),  pdFALSE, NULL, vDebounceTimerCallback);

    /* 7. Create FreeRTOS Tasks (Chapter 4 - Strict Priority Hierarchy) */
    xTaskCreate(Task_Flame_Handler,    "FlameHdlr",  2560, NULL, PRIO_FLAME_HANDLER,     NULL);
    xTaskCreate(Task_Button_Handler,   "BtnHdlr",    3072, NULL, PRIO_BUTTON_HANDLER,    &xButtonTaskHandle);
    xTaskCreate(Task_SafetyController, "SafetyCtrl", 4096, NULL, PRIO_SAFETY_CONTROLLER, NULL);
    xTaskCreate(Task_Read_MQ135,       "ReadMQ135",  2560, NULL, PRIO_SENSOR_READERS,    NULL);
    xTaskCreate(Task_Read_DHT22,       "ReadDHT22",  2560, NULL, PRIO_SENSOR_READERS,    NULL);
    xTaskCreate(Task_OLED_Gatekeeper,  "OledGatekp", 4096, NULL, PRIO_OLED_GATEKEEPER,   NULL);

    /* 8. Install Shared GPIO ISR Service & Attach Hardware Interrupts */
    gpio_install_isr_service(0);
    flame_sensor_init(flame_isr_handler, NULL);
    gpio_isr_handler_add(PIN_BTN_MUTE, btn_mute_isr_handler, NULL);
    gpio_isr_handler_add(PIN_BTN_MENU, btn_menu_isr_handler, NULL);

    if (flame_sensor_is_detected()) {
        xSemaphoreGive(xFlameSem);
    }

    xTimerStart(xTimerLed, 0);

    ESP_LOGI(TAG, "System Ready! (2-Btn GPIO7/GPIO10 | Tmr Svc Prio=%d | Tick=%d Hz)",
             configTIMER_TASK_PRIORITY, configTICK_RATE_HZ);
}
