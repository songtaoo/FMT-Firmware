/******************************************************************************
 * Copyright (c) 2022 PX4 Development Team.
 * Copyright (c) 2026 The Firmament Authors.
 * SPDX-License-Identifier: BSD-3-Clause
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are met:
 * 1. Redistributions of source code must retain the above copyright notice,
 *    this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the distribution.
 * 3. Neither the name PX4 nor the names of its contributors may be used to
 *    endorse or promote products derived from this software without specific
 *    prior written permission.
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS BE
 * LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
 * CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
 * SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
 * INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
 * CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
 * ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 *
 * ICP201xx I2C integration for FMT. OTP bootstrap and FIFO conversion were
 * adapted from PX4's ICP201XX driver. All polls are bounded.
 *****************************************************************************/
#include <firmament.h>
#include <math.h>

#include "driver/barometer/icp201xx.h"
#include "hal/barometer/barometer.h"
#include "hal/i2c/i2c.h"

#define ICP_MAX_DEVICES   2
#define ICP_DEVICE_ID     0x0c
#define ICP_VERSION       0xd3
#define ICP_EXPECTED_ID   0x63
#define ICP_MODE_SELECT   0xc0
#define ICP_DEVICE_STATUS 0xcd
#define ICP_FIFO_FILL     0xc4
#define ICP_FIFO_DATA     0xfa
#define ICP_FIFO_CONFIG   0xc3
#define ICP_INT_MASK      0xc2
#define ICP_MASTER_LOCK   0xbe
#define ICP_OTP_CFG1      0xac
#define ICP_OTP_ADDR      0xb5
#define ICP_OTP_CMD       0xb6
#define ICP_OTP_DATA      0xb8
#define ICP_OTP_STATUS    0xb9
#define ICP_OTP_STATUS2   0xbf
#define ICP_OTP_DEBUG2    0xbc
#define ICP_TRIM1_MSB     0x05
#define ICP_TRIM2_LSB     0x06
#define ICP_TRIM2_MSB     0x07

typedef struct {
    struct baro_device baro;
    rt_device_t i2c;
} icp201xx_t;

static icp201xx_t devices[ICP_MAX_DEVICES];
static uint8_t device_count;

/* The ICP201xx requires a dummy read after register access on I2C. */
static rt_err_t read_reg(icp201xx_t* ctx, uint8_t reg, uint8_t* value, uint8_t len)
{
    uint8_t dummy;
    rt_err_t ret = i2c_read_regs(ctx->i2c, reg, value, len);
    if (ret != RT_EOK) {
        return ret;
    }
    return i2c_read_reg(ctx->i2c, 0x00, &dummy);
}

static rt_err_t write_reg(icp201xx_t* ctx, uint8_t reg, uint8_t value)
{
    uint8_t dummy;
    RT_TRY(i2c_write_reg(ctx->i2c, reg, value));
    return i2c_read_reg(ctx->i2c, 0x00, &dummy);
}

static rt_err_t read8(icp201xx_t* ctx, uint8_t reg, uint8_t* value)
{
    return read_reg(ctx, reg, value, 1);
}

static rt_err_t mode_select(icp201xx_t* ctx, uint8_t mode)
{
    uint8_t status;
    for (uint8_t i = 0; i < 30; ++i) {
        RT_TRY(read8(ctx, ICP_DEVICE_STATUS, &status));
        if (status & 0x01) {
            return write_reg(ctx, ICP_MODE_SELECT, mode);
        }
        systime_mdelay(1);
    }
    return RT_ETIMEOUT;
}

static rt_err_t flush_fifo(icp201xx_t* ctx)
{
    uint8_t fill;
    RT_TRY(read8(ctx, ICP_FIFO_FILL, &fill));
    return write_reg(ctx, ICP_FIFO_FILL, fill | 0x80);
}

static rt_err_t otp_read(icp201xx_t* ctx, uint8_t address, uint8_t* value)
{
    uint8_t status;
    RT_TRY(write_reg(ctx, ICP_OTP_ADDR, address));
    RT_TRY(write_reg(ctx, ICP_OTP_CMD, 0x10));
    for (uint16_t i = 0; i < 100; ++i) {
        RT_TRY(read8(ctx, ICP_OTP_STATUS, &status));
        if (status == 0) {
            return read8(ctx, ICP_OTP_DATA, value);
        }
        systime_mdelay(1);
    }
    return RT_ETIMEOUT;
}

static rt_err_t bootstrap_otp(icp201xx_t* ctx, uint8_t version)
{
    uint8_t status, offset, gain, oscillator, value;

    if (version == 0xb2) {
        return RT_EOK; /* B2 ASIC bootstraps itself. */
    }
    RT_TRY(read8(ctx, ICP_OTP_STATUS2, &status));
    if (status & 0x01) {
        return RT_EOK;
    }

    RT_TRY(mode_select(ctx, 0x04));
    systime_mdelay(4);
    RT_TRY(write_reg(ctx, ICP_MASTER_LOCK, 0x1f));
    RT_TRY(read8(ctx, ICP_OTP_CFG1, &value));
    RT_TRY(write_reg(ctx, ICP_OTP_CFG1, value | 0x03));
    RT_TRY(read8(ctx, ICP_OTP_DEBUG2, &value));
    RT_TRY(write_reg(ctx, ICP_OTP_DEBUG2, value | 0x80));
    systime_mdelay(1);
    RT_TRY(write_reg(ctx, ICP_OTP_DEBUG2, value & ~0x80));
    RT_TRY(write_reg(ctx, 0xaf, 0x04));
    RT_TRY(write_reg(ctx, 0xb0, 0x04));
    RT_TRY(write_reg(ctx, 0xb1, 0x21));
    RT_TRY(write_reg(ctx, 0xb2, 0x20));
    RT_TRY(write_reg(ctx, 0xad, 0x10));
    RT_TRY(write_reg(ctx, 0xae, 0x80));

    RT_TRY(otp_read(ctx, 0xf8, &offset));
    RT_TRY(otp_read(ctx, 0xf9, &gain));
    RT_TRY(otp_read(ctx, 0xfa, &oscillator));
    RT_TRY(read8(ctx, ICP_TRIM1_MSB, &value));
    RT_TRY(write_reg(ctx, ICP_TRIM1_MSB, (value & ~0x3f) | (offset & 0x3f)));
    RT_TRY(read8(ctx, ICP_TRIM2_MSB, &value));
    RT_TRY(write_reg(ctx, ICP_TRIM2_MSB, (value & ~0x70) | ((gain & 0x07) << 4)));
    RT_TRY(read8(ctx, ICP_TRIM2_LSB, &value));
    RT_TRY(write_reg(ctx, ICP_TRIM2_LSB, (value & ~0x7f) | (oscillator & 0x7f)));
    RT_TRY(read8(ctx, ICP_OTP_STATUS2, &status));
    RT_TRY(write_reg(ctx, ICP_OTP_STATUS2, status | 0x01));
    RT_TRY(read8(ctx, ICP_OTP_CFG1, &value));
    RT_TRY(write_reg(ctx, ICP_OTP_CFG1, value & ~0x03));
    RT_TRY(write_reg(ctx, ICP_MASTER_LOCK, 0x00));
    return mode_select(ctx, 0x00);
}

static int32_t signed20(const uint8_t* bytes)
{
    uint32_t raw = ((uint32_t)(bytes[2] & 0x0f) << 16)
                 | ((uint32_t)bytes[1] << 8) | bytes[0];
    if (raw & 0x80000u) {
        raw |= 0xfff00000u;
    }
    return (int32_t)raw;
}

static rt_err_t baro_control(baro_dev_t baro, int cmd, void* arg)
{
    icp201xx_t* ctx = (icp201xx_t*)baro->parent.user_data;
    uint8_t fill;
    if (cmd == BARO_CMD_CHECK_READY) {
        if (arg == RT_NULL) {
            return RT_EINVAL;
        }
        RT_TRY(read8(ctx, ICP_FIFO_FILL, &fill));
        *(uint8_t*)arg = (fill & 0x1f) != 0;
    }
    return RT_EOK;
}

static rt_size_t baro_read(baro_dev_t baro, baro_report_t* report)
{
    icp201xx_t* ctx = (icp201xx_t*)baro->parent.user_data;
    uint8_t fill, fifo[96];
    float pressure = 0.0f, temperature = 0.0f;

    if (report == RT_NULL || read8(ctx, ICP_FIFO_FILL, &fill) != RT_EOK) {
        return 0;
    }
    fill &= 0x1f;
    if (fill == 0) {
        return 0;
    }
    if (fill > 16) {
        flush_fifo(ctx);
        return 0;
    }
    if (read_reg(ctx, ICP_FIFO_DATA, fifo, fill * 6) != RT_EOK) {
        return 0;
    }
    for (uint8_t i = 0; i < fill; ++i) {
        pressure += (signed20(&fifo[i * 6]) * (40000.0f / 131072.0f)) + 70000.0f;
        temperature += (signed20(&fifo[i * 6 + 3]) * (65.0f / 262144.0f)) + 25.0f;
    }
    report->pressure_Pa = pressure / fill;
    report->temperature_deg = temperature / fill;
    report->altitude_m = 44330.0f * (1.0f - powf(report->pressure_Pa / 101325.0f, 1.0f / 5.255f));
    report->timestamp_ms = systime_now_ms();
    return sizeof(*report);
}

static const struct baro_ops icp201xx_ops = {
    .baro_control = baro_control,
    .baro_read = baro_read,
};

rt_err_t drv_icp201xx_init(const char* i2c_device_name, const char* baro_device_name)
{
    icp201xx_t* ctx;
    uint8_t id, version;

    if (device_count >= ICP_MAX_DEVICES || i2c_device_name == RT_NULL
        || baro_device_name == RT_NULL) {
        return RT_EINVAL;
    }
    ctx = &devices[device_count];
    ctx->i2c = rt_device_find(i2c_device_name);
    if (ctx->i2c == RT_NULL || ctx->i2c->type != RT_Device_Class_I2CDevice) {
        return RT_ERROR;
    }
    RT_TRY(rt_device_open(ctx->i2c, RT_DEVICE_OFLAG_RDWR));
    RT_TRY(read8(ctx, ICP_DEVICE_ID, &id));
    RT_TRY(read8(ctx, ICP_DEVICE_ID, &id));
    RT_TRY(read8(ctx, ICP_VERSION, &version));
    if (id != ICP_EXPECTED_ID || (version != 0x00 && version != 0xb2)) {
        return RT_ERROR;
    }
    RT_TRY(mode_select(ctx, 0x00));
    systime_mdelay(2);
    RT_TRY(flush_fifo(ctx));
    RT_TRY(write_reg(ctx, ICP_FIFO_CONFIG, 0x00));
    RT_TRY(write_reg(ctx, ICP_INT_MASK, 0xff));
    RT_TRY(bootstrap_otp(ctx, version));
    RT_TRY(mode_select(ctx, 0x48)); /* Mode 2, continuous, pressure then temperature. */
    RT_TRY(flush_fifo(ctx));

    ctx->baro.ops = &icp201xx_ops;
    ctx->baro.bus_type = BARO_I2C_BUS_TYPE;
    RT_TRY(hal_baro_register(&ctx->baro, baro_device_name, RT_DEVICE_FLAG_RDWR, ctx));
    ++device_count;
    return RT_EOK;
}
