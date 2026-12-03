#include <firmament.h>
#include "module/math/rotation.h"

/* Both selected physical IMUs have the same mounting orientation in the
 * DroneerX6 ArduPilot hardware definition. Validate the sign of all axes
 * against a stationary and hand-rotated board before arming. */
void icm45686_rotate_to_frd(float data[3], uint8_t dev_id)
{
    (void)dev_id;
    rotation(ROTATION_ROLL_180_YAW_90, data, data + 1, data + 2);
}

/* RM3100 is installed without an additional board rotation. */
void rm3100_i2c_rotate_to_frd(float data[3], uint8_t dev_id)
{
    (void)data;
    (void)dev_id;
}
