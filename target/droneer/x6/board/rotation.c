#include <firmament.h>
#include "module/math/rotation.h"

/* The FMT driver already maps raw (x,y,z) to (x,-y,-z).
 * SPI2 and SPI3 need only yaw +90 here for FRD (y,x,-z). */
void icm45686_rotate_to_frd(float data[3], uint8_t dev_id)
{
    (void)dev_id;
    rotation(ROTATION_YAW_90, data, data + 1, data + 2);
}

/* RM3100 is installed without an additional board rotation. */
void rm3100_i2c_rotate_to_frd(float data[3], uint8_t dev_id)
{
    (void)data;
    (void)dev_id;
}
