# CUAV V6X V1 bench target

Based on the Droneer X6 BSP and the CUAV variant of ArduPilot Pixhawk6X.
Uses the repository FMU-V6C CMSIS, HAL and USB library symlinks.
Build from FMT-Firmware in WSL.

    RTT_EXEC_PATH=/usr/bin scons -C target/cuav/v6x -j8 --vehicle=Multicopter --airframe=1

The application starts at 0x08020000 after a 128 KiB bootloader.
No bootloader or IO firmware is included. Do not use for flight.
Leave propulsion and actuators disconnected. No PWM driver or FMTIO task.
Use a spare FAT card. Mounting is optional. No formatting, SD init script,
SD sysconfig or root folder cleanup. FMT services may still write to the card.

## Startup checks

Green PE4 means BSP post-initialization reached its end, even if a probe failed.
Use v6x_diag in the FMT shell to replay return codes and free heap bytes.
Zero indicates success. Use USART3 PD8/PD9 console or MAVLink console when available.
USB CDC carries MAVLink after configuration. A COM port alone does not confirm startup.
Compare boots without and with a card. Check SD register, SD init and SD FAT mount
separately. A missing stage may mean its prerequisite failed.

IMU0 ICM42688 on SPI2 PH5. IMU1 BMI088 on SPI3 PI8 gyro and PI4 accel.
SPI1 IMU is unused. Check axes on the bench. No automatic IMU failover.
ICP201xx I2C4 0x64 and I2C2 0x63 are probed. One is registered with the hub.
RM3100 on I2C4 0x20. FRAM on SPI5 PG7. All require hardware verification.

## Bench v2

v6x_diag reports SPI2 WHO_AM_I during warmup and up to three subsequent
reads at 10 ms intervals. Only 0x47 after warmup permits ICM42688 driver
initialization. The driver checks the ID again. IMU1 remains independent.
SD diagnostics separate device initialization, read-only LBA0 access and
FAT mount. Use an expendable card as other services can write after mount.

## Bench v4

SPI5 reads the JEDEC ID before FRAM registration and reads sector zero without
modifying it. Both ICP201xx devices are probed with bounded retries. The board
discards the first 14 successful FIFO reports per sensor, then selects the
first sensor providing a plausible pressure within the startup deadline.
v6x_diag prints the settled startup samples. Use mcn echo -n 3 sensor_baro
for live data from the selected barometer. This is not in-flight redundancy.
