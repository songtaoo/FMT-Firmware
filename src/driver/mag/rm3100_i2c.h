/* RM3100 magnetometer on an FMT I2C device (7-bit address 0x20). */
#ifndef RM3100_I2C_H__
#define RM3100_I2C_H__

#include <rtthread.h>

#ifdef __cplusplus
extern "C" {
#endif

rt_err_t drv_rm3100_i2c_init(const char* i2c_device_name, const char* mag_device_name,
                              uint32_t dev_flags);

/* Override on a board to transform the sensor axes into FRD. */
void rm3100_i2c_rotate_to_frd(float data[3], uint8_t dev_id);

#ifdef __cplusplus
}
#endif

#endif
