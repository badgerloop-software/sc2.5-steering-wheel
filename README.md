# sc2-steering-wheel

ESP32-S3 firmware for the steering-wheel HMI, built on Zephyr.

The board sends driver IO on CAN. The display shows various data about the cars modes, speed, bms, etc. The odometer value is stored in flash.

> **Repository origin:** This Car 2.5 repository was created from the [`v2.0.00`](https://github.com/badgerloop-software/sc2-steering-wheel/tree/v2.0.00) tag of the original [`badgerloop-software/sc2-steering-wheel`](https://github.com/badgerloop-software/sc2-steering-wheel) repository. The starting commit is `445536f`.

## Build

1. Run `git submodule update --init`.
2. Get the `zephyr-compiler` Docker image from [`zephyr-docker-image`](https://github.com/badgerloop-software/zephyr-docker-image), cloned next to this repository.
3. From the `zephyr-docker-image` folder, run:

```powershell
.\build.ps1 -b mcu_esp32_s3/esp32s3/procpu -d build -s -p -a ..\sc2.5-steering-wheel\
```

Use the full board name. `mcu_esp32_s3` alone fails, because the chip has two cores and Zephyr needs to know which one to build for. `-s` also builds the MCUboot bootloader, and `-p` does a clean build.

## Only one core is used

The ESP32-S3 has two cores, but everything runs on the first one (`procpu`). Zephyr 4.4.2 cannot schedule threads across both ESP32-S3 cores, and using the second one (`appcpu`) would need its own separate image, which is not set up. Do not build for `appcpu`.

Zephyr support for both cores is in progress in [zephyrproject-rtos/zephyr#120082](https://github.com/zephyrproject-rtos/zephyr/pull/120082). Once it is released, the Docker image has to be updated to that version.

## Threads

A lower priority number runs first.

| Work | Runs in | Priority | Rate | Role |
|------|---------|----------|------|------|
| `sampleIO` | System work queue | Ahead of all threads | 100 Hz | Read pedal and buttons |
| CAN receive | `ZephyrCAN` thread | 7 | On each message | Read BMS, PDC and powertrain frames |
| `canTxTask` | Own thread | 7 | 50 Hz | Send driver inputs |
| `displayTask` | Own thread | 10 | About 20 Hz | Update odometer and TFT |

## Modules

1. `IOManagement` reads pins, sets pedal scale, and toggles buttons.
2. `canSteering` receives and sends the CAN messages below. The IDs are in `inc/const.h`.
3. `display` draws the UI.
4. `tft` provides the TFT_eSPI-style drawing calls that `display` uses, on top of Zephyr's display driver.
5. `odometer` stores tenths of a mile in flash through the `EEPROM` library.

## CAN IDs

Transmit:

- `0x103` BPS fault light
- `0x300` digital pack
- `0x301` regen
- `0x302` throttle
- `0x303` eco or power mode
- `0x304` hazards
- `0x399` steering wheel is on

Receive:

- `0x108` and `0x109` BMS
- `0x207` direction from the PDC
- `0x208` mph from the PDC
- `0x210` cruise status from the PDC
- `0x505` BPS fault from powertrain (`0x01` means fault)

`0x200`, `0x201` and `0x302` are also received, but nothing uses them yet.

## Pins

These are placeholders until the ESP32-S3 wiring is final. To change an input, edit both `app.overlay` and `inc/IOManagement.h`. The TFT control pins are in `app.overlay`; the SPI and CAN pins come from the board files.

| Function | GPIO |
|----------|------|
| Throttle ADC | 1 |
| Regen button | 35 |
| Headlight | 16 |
| Left blink | 17 |
| Right blink | 18 |
| Direction | 8 |
| Horn | 15 |
| Hazards | 47 |
| Drive mode | 4 |
| Cruise main | 36 |
| Cruise increment | 37 |
| Cruise decrement | 38 |
| CAN TX | 5 |
| CAN RX | 6 |
| TFT MOSI | 11 |
| TFT SCLK | 12 |
| TFT CS | 10 |
| TFT MISO | 13 |
| TFT DC | 9 |
| TFT reset | 7 |

## TODO

- [ ] Set the real pins.
- [ ] Measure `THROTTLE_ADC_REST` and `THROTTLE_ADC_FULL` again on the ESP32-S3. The current values are from the old ESP32, and Zephyr scales ADC readings differently.
- [ ] Test on hardware. The Zephyr version has only been built and checked on a PC.
