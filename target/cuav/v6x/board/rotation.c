#include <firmament.h>
#include "module/math/rotation.h"

/* Pixhawk6X hwdef, FMUV6_BOARD_CUAV_6X. */
void icm42688_rotate_to_frd(float data[3], uint8_t dev_id)
{
    (void)dev_id;
    rotation(ROTATION_ROLL_180_YAW_270, data, data + 1, data + 2);
}

void bmi088_rotate_to_frd(float data[3], uint8_t dev_id)
{
    (void)dev_id;
    rotation(ROTATION_PITCH_180, data, data + 1, data + 2);
}

void rm3100_i2c_rotate_to_frd(float data[3], uint8_t dev_id)
{
    (void)dev_id;
    rotation(ROTATION_PITCH_180, data, data + 1, data + 2);
}
