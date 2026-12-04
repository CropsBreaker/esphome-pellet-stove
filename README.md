# ESP32 Pellet Stove Controller

ESPHome firmware for monitoring and controlling a pellet stove with an ESP32. It reads flue-gas and water temperatures, runs a startup/shutdown state machine, and modulates pellet feed using a PID controller and a timed “smart bucket.” It also exposes controls and diagnostics through the ESPHome API.

> **Safety:** This project controls combustion equipment and relays that may be connected to hazardous voltages. It is not a certified or stand-alone safety system. Use appropriate independent hardware protections, verify the installation and fail-safe behavior on your specific stove, and have electrical and combustion work performed by qualified people. Do not rely on remote controls or this firmware as the only means of stopping the stove.

## Repository layout

| Path | Purpose |
|---|---|
| `stove.yaml` | Main ESPHome configuration; selects the ESP32 DevKit board and includes the component packages. |
| `stove_logic.h` | PID, pellet-feed, startup/run monitoring, and anti-clogging control loop. |
| `common/base.yaml` | ESPHome API encryption, Wi-Fi, OTA, and logging configuration. |
| `common/*.yaml.example` | Templates for local Wi-Fi, OTA, and secret configuration. |
| `hardware/stove_hal.yaml` | GPIO assignments, sensors, physical switch, relays, and diagnostics. |
| `logic/stove_control.yaml` | State, exposed controls, scripts, status sensor, and backup-heater logic. |

## Hardware and GPIO

The configuration targets an ESP32 DevKit (`esp32dev`) using the Arduino framework.

| Component | ESP32 pin | Configuration |
|---|---:|---|
| MAX6675 clock | GPIO 18 | SPI clock |
| MAX6675 data | GPIO 19 | SPI MISO |
| MAX6675 chip select | GPIO 21 | Flue-gas sensor |
| DS18B20 data | GPIO 4 | 1-Wire water-temperature bus |
| Auger relay | GPIO 26 | Pellet-feed motor |
| Smoke-fan relay | GPIO 25 | Exhaust fan |
| Igniter relay | GPIO 33 | Spark plug |
| Water-pump relay | GPIO 32 | Circulation pump |
| Backup-heater relay | GPIO 27 | Backup heat enable |
| Physical switch | GPIO 16 | Pull-down input; 2-second debounce |
| Error LED | GPIO 14 | Critical fault indicator |
| Startup LED | GPIO 13 | Internal startup indicator |
| Run LED | GPIO 22 | Internal run indicator |

The DS18B20 address is currently configured as `0x9f0192d446c62528` in `hardware/stove_hal.yaml`; update it there if the sensor is replaced. The MAX6675 reading is sampled every 2 seconds and filtered; the water reading is also sampled every 2 seconds and smoothed.

## Setup and flashing

1. Install ESPHome and connect the ESP32.
2. Copy `common/wifi.yaml.example` to `common/wifi.yaml` and `common/ota.yaml.example` to `common/ota.yaml`, then set your Wi-Fi network and fallback access-point name. Use `common/secrets.yaml.example` as a template for ESPHome's `secrets.yaml` alongside `stove.yaml`, and provide `api_encryption_key`, `wifi_password`, and `ota_password`. Keep real credentials out of version control; local secrets and `common` configuration files are ignored.
3. Check that the DS18B20 address and GPIO assignments match your hardware. Review relay polarity and safe states against the actual interface circuitry before connecting the stove.
4. Validate and flash from the repository root:

   ```sh
   esphome config stove.yaml
   esphome run stove.yaml
   ```

   For subsequent diagnostics, use `esphome logs stove.yaml`.

The configuration enables the encrypted ESPHome API and password-protected OTA updates. Wi-Fi and API reboot timeouts are disabled (`reboot_timeout: 0s`); loss of connectivity will therefore not itself trigger an automatic reboot.

## Controls and diagnostics

The ESPHome API exposes these principal entities:

| Entity | Purpose |
|---|---|
| `PHYSICAL_SWITCH` | Physical heat-demand input. |
| `WEB_CONTROL_ENABLE` | Remote heat-demand input. The stove demand is active when either this or the physical switch is active. Turning off one demand does not stop the stove while the other remains active. |
| `STOVE_PWR_STATUS` | Master state-machine control. Turning it on starts ignition; turning it off starts the controlled shutdown sequence. |
| `STOVE_STATUS` | Text status, including startup, run, shutdown, and fault states. |
| `ANTI_CLOGGING_MODE` | When the stove is off, requests an auger pulse of 6 seconds every 12 seconds. It turns itself off if the stove is running, fault-locked, or the flue temperature is 40 °C or higher. |
| `COCLEA_BYPASS` | Inhibits automatic auger pulses and prevents startup while enabled. |
| `RESET_ERROR_BUTTON` | Clears a latched fault only when the master stove control is off. |
| `SIMULATE_IGNITION_FAIL` | Test control that deliberately triggers the critical-fault sequence. Use only in a safe test setup. |
| `SMOKE_FAN`, `SPARK_PLUG`, `COCLEA_MOTOR`, `WATER_PUMP`, `BACKUP_HEATER` | Exposed hardware switches. Directly operating relays can bypass normal sequencing; use with care. |
| `BACKUP_STATUS` | Reports the backup-heater relay state. |
| `SMOKE_TEMP`, `WATER_TEMP` | Flue-gas and water temperature sensors. |
| `WiFi Signal dB`, `WiFi Signal Percent`, `Stove Reset Reason` | Network and device diagnostics. |

The error, startup, and run LEDs are GPIO outputs; the startup and run LED switches are internal and are not exposed as controllable API switches.

## Operating behavior

### Startup

- The master control initializes the startup timer and PID state. Startup is refused if the fault lock is set or `COCLEA_BYPASS` is enabled.
- The startup script turns on the startup indicator. If flue temperature is below the run minimum (50 °C), the auger pre-loads for up to 90 seconds, stopping early if the flue reaches the 70 °C ignition threshold or a fault occurs.
- During startup, the control loop enables the smoke fan and water pump. It enables the igniter below 40 °C and turns it off above 50 °C.
- Reaching 70 °C flue temperature enters run mode. Failure to reach the threshold within 10 minutes from startup triggers a latched startup-timeout fault.

### Run and pellet feed

The run loop checks every second and calculates PID output on a 5-second cycle. Current defaults in `logic/stove_control.yaml` are:

| Setting | Default |
|---|---:|
| Water target | 60 °C |
| PID gains (`K_p`, `K_i`, `K_d`) | 0.2, 0.005, 0.0 |
| PID output range | 0 to 0.65 |
| Minimum keep-alive output | 0.125 |
| Smart-bucket capacity | 4.5 seconds |
| Minimum bucket-triggered motor run | 2 seconds |
| Minimum rest time used when calculating a bucket-triggered run | 2.5 seconds |

PID output accumulates as requested auger-on time in a capped bucket. When enough time accumulates, the controller schedules a timed auger pulse. If the bucket has not reached its minimum and the flue is below 130 °C while water is below target, it uses a 35% cycle pulse instead. Pellet feed is suppressed when water is more than 5 °C above target. These values are code defaults, not user-adjustable dashboard entities; change the configuration/source and reflash to tune them.

### Shutdown, faults, and backup heat

- Normal shutdown stops the auger and igniter, runs the smoke fan, and waits for flue temperature below 80 °C and water temperature below 60 °C. It waits at most 45 minutes, then runs the fan for a further 2 minutes before turning off the fan and pump.
- A water-sensor failure, water temperature above 80 °C, run-mode flue temperature below 50 °C (flame loss), flue temperature above 350 °C, or startup timeout triggers a critical exit.
- Critical exit latches the fault across reboots, stops the auger and igniter, turns off backup heat, runs the smoke fan and water pump, lights the error indicator, and begins the shutdown/cooling sequence. Fault reset is refused while the master control is on.
- The backup-heater manager checks every 2 seconds. It enables the backup relay when there is heat demand, the error indicator is on, and both the pump and smoke fan are off. Otherwise it disables the relay. Releasing the physical switch explicitly disables backup heat; if remote heat demand remains active, the manager can enable it again when its conditions are met.

Fault and status strings currently used include `OFF`, `START_LOAD_PELLET`, `START_WAITING_FIRE`, `RUN_OK`, `TURNING_OFF`, `ERROR_LATCHED`, `ERROR_WATER_SENSOR_FAIL`, `ERROR_WATER_OVERHEAT`, `ERROR_STARTUP_TIMEOUT`, `ERROR_FLAME_LOSS`, and `ERROR_SMOKE_OVERHEAT`.

## Logging

ESPHome logging is configured at `DEBUG`. PID loop messages use the `PID_CTRL` tag; state transitions use `STATE_MGR`; safety events use `SAFETY`. Use the ESPHome logs command during commissioning and troubleshooting.
