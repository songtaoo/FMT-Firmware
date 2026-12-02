/* ICP201xx I2C barometer (7-bit address 0x63). */
#ifndef ICP201XX_H__
#define ICP201XX_H__

#include <rtthread.h>

#ifdef __cplusplus
extern "C" {
#endif

rt_err_t drv_icp201xx_init(const char* i2c_device_name, const char* baro_device_name);

#ifdef __cplusplus
}
#endif

#endif
