/* ICM45686 IMU over SPI; one instance per physical sensor. */
#ifndef ICM45686_H__
#define ICM45686_H__

#include <rtthread.h>

#ifdef __cplusplus
extern "C" {
#endif

rt_err_t drv_icm45686_init(const char* spi_device_name, const char* gyro_device_name,
                            const char* accel_device_name, uint32_t dev_id);

/* Override in board/rotation.c for each DroneerX6 IMU orientation. */
void icm45686_rotate_to_frd(float data[3], uint8_t dev_id);

#ifdef __cplusplus
}
#endif

#endif
