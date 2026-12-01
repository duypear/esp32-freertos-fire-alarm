# Smart Fire & Hazard Warning System

An ESP32-C3-based fire and hazardous-gas monitoring prototype built with **ESP-IDF, C, and FreeRTOS**. It monitors environmental sensors and provides audible, visual, and OLED alerts when a potential hazard is detected.

> **Safety notice:** This is an educational prototype, not a certified fire alarm or life-safety system. Validate sensor thresholds, wiring, and response behavior before testing. Do not rely on this project as the sole means of fire or gas protection.

## Features

- Flame detection using a digital flame sensor
- Gas/air-quality monitoring using an MQ-135 module
- Temperature and humidity monitoring using DHT22
- FreeRTOS multitasking with dedicated sensor, controller, actuator, and display tasks
- Queue-based communication between tasks
- Interrupt-driven emergency push button
- FSM-based alarm-state management
- Buzzer, LED, and SSD1306 OLED notifications

## Hardware

| Component | Purpose |
|---|---|
| ESP32-C3 DevKit | Main controller |
| MQ-135 module | Gas/air-quality sensing |
| DHT22 | Temperature and humidity |
| Flame sensor | Flame detection |
| SSD1306 OLED (128×64, I²C) | Status display |
| Buzzer and LED | Audible and visual alerts |
| Push button | Manual emergency trigger |

**Wiring notes:** Check the pin assignments in `main/include/config.h` and confirm them against your board. MQ-135 modules commonly require a 5 V heater supply; verify the module's output voltage is safe for ESP32-C3 GPIO/ADC inputs. Use a common ground and check the DHT22 pull-up requirements.

## System Diagrams

### UML Use Case Diagram
![UML Use Case Diagram](images/usecase-diagram.png)

### UML Activity Diagram (Swimlanes & FreeRTOS Multitasking)
![UML Activity Diagram](images/activity-diagram.png)

### UML State Machine Diagram (Hierarchical FSM)
![UML State Machine Diagram](images/fsm-state-diagram.png)

### Hardware Schematic
![Hardware schematic](images/hardware-schematic.png)

### System Flowchart
![System flowchart](images/system-flowchart.png)

## FreeRTOS Architecture

![FreeRTOS System Architecture Map](images/freertos-architecture.png)

| Task | Priority | Responsibility |
|---|---|---|
| `Task_Flame_Handler` (`FlameHdlr`) | 6 | Deferred Flame ISR handler (`xFlameSem`), `50 ms` debounce confirm, latches `BIT_FIRE` |
| `Task_Button_Handler` (`BtnHdlr`) | 5 | Deferred 2-button ISR handler (`TaskNotify`), short / `1.5 s` hold detection & `200 ms` lockout |
| `Task_SafetyController` (`SafetyCtrl`) | 4 | Multi-sensor fusion FSM (`xHazardEventGroup`), NVS persistence, alarm & display dispatch |
| `Timer Daemon` (`Tmr Svc`) | 3 | Executes non-blocking software timer callbacks (`xTimerLed`, `xTimerBuzzer`, `xTimerDebounce`) |
| `Task_Read_MQ135` (`ReadMQ135`) | 2 | Periodic (`200 ms`) MQ-135 ADC sampling, 5-sample moving average & 3 s baseline calibration |
| `Task_Read_DHT22` (`ReadDHT22`) | 2 | Periodic (`2000 ms`) DHT22 1-Wire reading, 10 s rate-of-rise & 3-strike fault detection |
| `Task_OLED_Gatekeeper` (`OledGatekp`) | 1 | Exclusive I²C gatekeeper rendering 3 OLED pages (Live, Diagnostics, Event Log) |

The firmware decouples all hardware interfaces through 6 FreeRTOS IPC primitives:

- `xFlameSem` (Binary Semaphore) — deferred Flame GPIO ISR wakeup
- `TaskNotify` (Bitmask Task Notification) — lightweight 2-button ISR signaling (`BTN1` / `BTN2`)
- `xMainEventQueue` (Queue, depth 16) — structured sensor and button event pipeline to `SafetyCtrl`
- `xHazardEventGroup` (Event Group, 6 bits) — multi-sensor fusion flags (`BIT_FIRE`, `BIT_GAS_HIGH`, `BIT_TEMP_HIGH`, `BIT_TEMP_RISE`, `BIT_SENSOR_FAULT`, `BIT_MANUAL_ALARM`)
- `xStateMutex` (Mutex with priority inheritance) — atomic protection for `SystemState_t` & NVS Flash saves
- `xOledQueue` (Mailbox, depth 1 via `xQueueOverwrite`) — latest dashboard snapshot for `OledGatekp`

### FreeRTOS Scheduling Timelines

**Case 1 — Normal periodic operation (`LEVEL_SAFE`)**

![Normal operation timeline](images/freertos-timeline-normal.png)

**Case 2 — Flame ISR & fire emergency (`LEVEL_FIRE_EMERGENCY`)**

![Fire detection timeline](images/freertos-timeline-fire.png)

**Case 3 — Button ISR (Manual alarm & 1.5 s hold reset)**

![Emergency button ISR timeline](images/freertos-timeline-button-isr.png)

**Case 4 — Multi-sensor fusion escalation (`LEVEL_WARNING` → `LEVEL_FIRE_EMERGENCY`)**

![Multi-sensor fusion timeline](images/freertos-timeline-fusion.png)

> The timelines are conceptual illustrations following the *FreeRTOS Kernel Book* conventions. Actual scheduling depends on task priorities, blocking states, interrupt activity, and execution time. `vTaskDelayUntil()` maintains a periodic release schedule but does not guarantee execution at an exact instant when a higher-priority task is ready.

## Project Structure

```text
esp32-freertos-fire-alarm/
├── images/
│   ├── usecase-diagram.png
│   ├── activity-diagram.png
│   ├── fsm-state-diagram.png
│   ├── freertos-architecture.png
│   ├── hardware-schematic.png
│   ├── system-flowchart.png
│   ├── freertos-timeline-normal.png
│   ├── freertos-timeline-fire.png
│   ├── freertos-timeline-button-isr.png
│   └── freertos-timeline-fusion.png
├── slides/
│   └── ESP32_FreeRTOS_Fire_Alarm_Report_VI.pptx
├── fire_alarm-main/
│   ├── main/
│   │   ├── include/
│   │   ├── main.c
│   │   ├── dht22.c
│   │   ├── flame.c
│   │   ├── mq135.c
│   │   └── oled_ssd1306.c
│   ├── CMakeLists.txt
│   ├── README.md
│   └── BAO_CAO_HE_THONG_BAO_CHAY.md
├── Smart_Fire_Safety_System_ESP32C3_FreeRTOS.pptx
├── Smart_Fire_Safety_System_ESP32C3_FreeRTOS.pdf
└── README.md
```

## Build and Flash

Install and configure ESP-IDF, then run these commands from the ESP-IDF project directory (currently `fire_alarm-main/`, where `CMakeLists.txt` is located):

```bash
idf.py set-target esp32c3
idf.py build
idf.py -p PORT flash monitor
```

Replace `PORT` with the serial port assigned to your ESP32-C3 board.

## Validation Checklist

- [ ] Confirm GPIO assignments and sensor output polarity.
- [ ] Verify sensor readings and OLED updates.
- [ ] Calibrate and validate the MQ-135 threshold for the intended environment.
- [ ] Test buzzer/LED patterns and emergency-button behavior.
- [ ] Confirm queue behavior and error handling under expected conditions.

## Technologies

**ESP32-C3 · C · ESP-IDF · FreeRTOS · CMake**

## Author

Embedded systems and IoT project focused on sensor integration, real-time task scheduling, and event-driven alarm control.
