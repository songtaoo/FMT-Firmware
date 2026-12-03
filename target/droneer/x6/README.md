# Droneer X6 target (bring-up)

Build in the WSL Ubuntu 22.04 checkout:

```sh
cd ~/FMT-Firmware
scons -C target/droneer/x6 -j$(nproc) --vehicle=Multicopter --airframe=1
```

Outputs are `build/fmt_droneer-x6.elf`, `.bin`, and `.map` beneath this target. The application linker origin is `0x08020000` (128 KiB reserved for the bootloader). The target uses STM32H753II and a 16 MHz HSE. The bundled STM32 libraries are relative symlinks to the existing V6C copy in this repository, so build from a checkout that preserves symlinks.

## Physical mapping

| Function | Pins / device | FMT name |
| --- | --- | --- |
| IMU0 | ICM45686, SPI2 PI1/PI2/PI3, CS PH5 | `gyro0`, `accel0` |
| IMU1 | ICM45686, SPI3 PC10/PC11/PB2, CS PI4 | `gyro1`, `accel1` |
| Magnetometer | RM3100, I2C4 PF14/PF15, address `0x20` | `mag0` |
| Barometer | ICP201xx, I2C4 PF14/PF15, address `0x63` | `barometer` |
| FRAM | SPI5 PF7/PH7/PF11, CS PG7 | `spi5_dev1` |
| FMU PWM 1–4 | TIM5: PI0, PH12, PH11, PH10 | `aux_out` channels 1–4 |
| FMU PWM 5–6 | TIM4: PD13, PD14 | `aux_out` channels 5–6 |
| FMU PWM 7–8 | TIM12: PH6, PH9 | `aux_out` channels 7–8 |
| IO MCU | USART6 PC6/PC7 | `serial5`, `main_out` |
| SD card | SDMMC2 PD6/PD7/PB14/PB15/PG11/PB4 | `sd0` |

The selected IMUs are the physical SPI2 and SPI3 parts. The third SPI1 IMU is not initialized. Both selected IMUs have `ROTATION_ROLL_180_YAW_90` board rotation, based on the DroneerX6 ArduPilot hardware definition. FMT's current INS uses IMU0; IMU1 is published without automatic failover or fusion.

## Limits before flight or flashing

The build confirms compilation and linking only. The new ICM45686, ICP201xx and RM3100 drivers require real-board readout checks. Validate WHO_AM_I, data-ready timing, stationary gravity, each gyro axis, pressure, compass heading, SD and FRAM access, IO MCU communications, and all eight PWM pins on a bench without propellers. Check the actual MCU marking and bootloader compatibility before programming. PX4's Droneer X6 bootloader declares board ID `5801`; this target does not yet provide a `.px4` package or uploader, and the raw `.bin` must not be treated as an automatically compatible update.

ADC channels monitor sensor and auxiliary power rails. There is no confirmed battery voltage/current mapping for FMT, so the battery PMU initialization is disabled. The PB10 heater is also disabled until an ICM45686 temperature callback and control loop are implemented. These are required bring-up items before flight. No hardware test or flash was performed as part of this port.
