/******************************************************************************
 * Copyright 2026 The Firmament Authors. All Rights Reserved.
 * Licensed under the Apache License, Version 2.0.
 *
 * RM3100 I2C port for Firmament. Register setup follows the existing FMT
 * SPI driver; the board's I2C wiring is documented in DroneerX6 hwdef.dat
 * and PX4's rc.board_sensors.
 *****************************************************************************/
#include <firmament.h>

#include "driver/mag/rm3100_i2c.h"
#include "hal/i2c/i2c.h"
#include "hal/mag/mag.h"

#define RM3100_REVID_REG 0x36
#define RM3100_REVID     0x22
#define RM3100_TMRC_REG  0x0B
#define RM3100_CMM_REG   0x01
#define RM3100_CCX_REG   0x04
#define RM3100_DATA_REG  0x24
#define RM3100_STATUS    0x34
#define RM3100_SCALE     (0.01f / 75.0f) /* CC=200: uT/count to gauss */

static rt_device_t rm3100_i2c_dev;

RT_WEAK void rm3100_i2c_rotate_to_frd(float data[3], uint8_t dev_id)
{
    (void)data;
    (void)dev_id;
}

static int32_t signed24(const uint8_t* bytes)
{
    uint32_t value = ((uint32_t)bytes[0] << 16) | ((uint32_t)bytes[1] << 8) | bytes[2];
    if (value & 0x800000u) {
        value |= 0xff000000u;
    }
    return (int32_t)value;
}

static rt_size_t rm3100_i2c_read(mag_dev_t mag, rt_off_t pos, void* data, rt_size_t size)
{
    uint8_t status;
    uint8_t raw[9];
    float* gauss = (float*)data;
    (void)pos;

    if (data == RT_NULL || size < 3 * sizeof(float)
        || i2c_read_reg(rm3100_i2c_dev, RM3100_STATUS, &status) != RT_EOK
        || !(status & 0x80)
        || i2c_read_regs(rm3100_i2c_dev, RM3100_DATA_REG, raw, sizeof(raw)) != RT_EOK) {
        return 0;
    }

    gauss[0] = signed24(raw) * RM3100_SCALE;
    gauss[1] = signed24(raw + 3) * RM3100_SCALE;
    gauss[2] = signed24(raw + 6) * RM3100_SCALE;
    rm3100_i2c_rotate_to_frd(gauss, (uint32_t)mag->parent.user_data & 0x7f);
    return 3 * sizeof(float);
}

static const struct mag_ops rm3100_i2c_ops = {
    .mag_config = RT_NULL,
    .mag_control = RT_NULL,
    .mag_read = rm3100_i2c_read,
};

rt_err_t drv_rm3100_i2c_init(const char* i2c_device_name, const char* mag_device_name,
                              uint32_t dev_flags)
{
    static struct mag_device mag = {
        .ops = &rm3100_i2c_ops,
        .bus_type = MAG_I2C_BUS_TYPE,
    };
    uint8_t id;
    const uint8_t cc200[6] = { 0, 200, 0, 200, 0, 200 };

    if (i2c_device_name == RT_NULL || mag_device_name == RT_NULL) {
        return RT_EINVAL;
    }
    rm3100_i2c_dev = rt_device_find(i2c_device_name);
    if (rm3100_i2c_dev == RT_NULL || rm3100_i2c_dev->type != RT_Device_Class_I2CDevice) {
        return RT_ERROR;
    }
    RT_TRY(rt_device_open(rm3100_i2c_dev, RT_DEVICE_OFLAG_RDWR));
    RT_TRY(i2c_read_reg(rm3100_i2c_dev, RM3100_REVID_REG, &id));
    if (id != RM3100_REVID) {
        return RT_ERROR;
    }
    RT_TRY(i2c_write_reg(rm3100_i2c_dev, RM3100_TMRC_REG, 0x94)); /* 150 Hz */
    /* Write the contiguous cycle-count registers one at a time. */
    for (uint8_t i = 0; i < sizeof(cc200); i++) {
        RT_TRY(i2c_write_reg(rm3100_i2c_dev, RM3100_CCX_REG + i, cc200[i]));
    }
    RT_TRY(i2c_write_reg(rm3100_i2c_dev, RM3100_CMM_REG, 0x71));
    return hal_mag_register(&mag, mag_device_name, RT_DEVICE_FLAG_RDWR, (void*)dev_flags);
}
