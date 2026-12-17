/******************************************************************************
 * Copyright (c) 2023 PX4 Development Team.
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
 * ICM45686 SPI/FIFO driver for FMT. Register values and the 20-bit FIFO
 * layout were adapted from PX4's InvenSense_ICM45686 driver.
 *****************************************************************************/
#include <firmament.h>

#include "driver/imu/icm45686.h"
#include "hal/accel/accel.h"
#include "hal/gyro/gyro.h"
#include "hal/spi/spi.h"

#define ICM_MAX_DEVICES 3
#define ICM_WHO_AM_I    0x72
#define ICM_DEVICE_ID   0xe9
#define ICM_MISC2       0x7f
#define ICM_PWR_MGMT0   0x10
#define ICM_ACCEL_CFG0  0x1b
#define ICM_GYRO_CFG0   0x1c
#define ICM_FIFO_CFG0   0x1d
#define ICM_FIFO_CFG3   0x21
#define ICM_FIFO_CFG4   0x22
#define ICM_FIFO_COUNT  0x12
#define ICM_FIFO_DATA   0x14
#define ICM_FIFO_PACKET 20
#define ICM_FIFO_BURST  12 /* spi_read_multi_reg8 takes an 8-bit length */
#define ICM_ONE_G       9.80665f
#define ICM_RAD_PER_DEG 0.017453292519943295f

typedef struct {
    struct gyro_device gyro;
    struct accel_device accel;
    rt_device_t spi;
    float accel_sample[3];
    float gyro_sample[3];
    uint8_t id;
    uint8_t pending; /* bit 0: gyro unread; bit 1: accel unread */
} icm45686_t;

static icm45686_t devices[ICM_MAX_DEVICES];
static uint8_t device_count;

RT_WEAK void icm45686_rotate_to_frd(float data[3], uint8_t dev_id)
{
    (void)data;
    (void)dev_id;
}

RT_WEAK void icm45686_fifo_temperature(uint8_t id, int16_t raw)
{
    (void)id;
    (void)raw;
}

static int32_t signed20(uint8_t msb, uint8_t lsb, uint8_t low_nibble)
{
    uint32_t value = ((uint32_t)msb << 12) | ((uint32_t)lsb << 4) | low_nibble;
    if (value & 0x80000u) {
        value |= 0xfff00000u;
    }
    return (int32_t)value;
}

static rt_err_t modify_reg(rt_device_t spi, uint8_t reg, uint8_t set, uint8_t clear)
{
    uint8_t value;
    RT_TRY(spi_read_reg8(spi, reg, &value));
    return spi_write_reg8(spi, reg, (value & ~clear) | set);
}

static rt_err_t icm_start(icm45686_t* ctx)
{
    uint8_t whoami, reset;
    for (uint8_t i = 0; i < 3; ++i) {
        RT_TRY(spi_read_reg8(ctx->spi, ICM_WHO_AM_I, &whoami));
        if (whoami != ICM_DEVICE_ID) {
            return RT_ERROR;
        }
    }
    RT_TRY(spi_write_reg8(ctx->spi, ICM_MISC2, 0x02));
    systime_mdelay(2);
    RT_TRY(spi_read_reg8(ctx->spi, ICM_MISC2, &reset));
    if (reset & 0x02) {
        return RT_ERROR;
    }
    RT_TRY(spi_write_reg8(ctx->spi, ICM_PWR_MGMT0, 0x0f));
    systime_mdelay(30);

    /* 1600 Hz, +/-32 g and +/-4000 dps. High-resolution FIFO uses these
       full-scale ranges irrespective of the legacy FMT config requests. */
    RT_TRY(modify_reg(ctx->spi, ICM_ACCEL_CFG0, 0x05, 0x77));
    RT_TRY(modify_reg(ctx->spi, ICM_GYRO_CFG0, 0x05, 0xf7));
    RT_TRY(modify_reg(ctx->spi, ICM_FIFO_CFG4, 0, 0x04));
    RT_TRY(spi_write_reg8(ctx->spi, ICM_FIFO_CFG3, 0));
    RT_TRY(spi_write_reg8(ctx->spi, ICM_FIFO_CFG0, 0));
    RT_TRY(spi_write_reg8(ctx->spi, ICM_FIFO_CFG0, 0x9f));
    RT_TRY(spi_write_reg8(ctx->spi, ICM_FIFO_CFG3, 0x0f));
    ctx->pending = 0;
    return RT_EOK;
}

static rt_err_t read_fifo(icm45686_t* ctx)
{
    uint8_t count_buf[2];
    uint8_t fifo[ICM_FIFO_PACKET * ICM_FIFO_BURST];
    uint16_t count;
    uint8_t packets;
    const uint8_t* sample = RT_NULL;

    RT_TRY(spi_read_multi_reg8(ctx->spi, ICM_FIFO_COUNT, count_buf, 2));
    count = (uint16_t)count_buf[0] | ((uint16_t)count_buf[1] << 8);
    if (count == 0) {
        return RT_EBUSY;
    }
    if (count > 409) { /* 8 KB FIFO / 20-byte packet */
        RT_TRY(spi_write_reg8(ctx->spi, ICM_FIFO_CFG3, 0));
        RT_TRY(spi_write_reg8(ctx->spi, ICM_FIFO_CFG0, 0));
        RT_TRY(spi_write_reg8(ctx->spi, ICM_FIFO_CFG0, 0x9f));
        RT_TRY(spi_write_reg8(ctx->spi, ICM_FIFO_CFG3, 0x0f));
        return RT_ERROR;
    }
    packets = count > ICM_FIFO_BURST ? ICM_FIFO_BURST : (uint8_t)count;
    RT_TRY(spi_read_multi_reg8(ctx->spi, ICM_FIFO_DATA, fifo,
                               packets * ICM_FIFO_PACKET));

    for (uint8_t i = 0; i < packets; ++i) {
        const uint8_t* candidate = &fifo[i * ICM_FIFO_PACKET];
        /* Both sensors present, 20-bit extension valid, ODR timestamp. */
        if ((candidate[0] & 0xfc) == 0x78) {
            sample = candidate;
        }
    }
    if (sample == RT_NULL) {
        return RT_ERROR;
    }

    icm45686_fifo_temperature(ctx->id, (int16_t)(sample[13] | ((uint16_t)sample[14] << 8)));

    /* The 20-bit FIFO is little-endian. The extension byte contains the
       accel nibble in bits 7:4 and gyro nibble in bits 3:0. */
    for (uint8_t axis = 0; axis < 3; ++axis) {
        uint8_t accel_offset = 1 + axis * 2;
        uint8_t gyro_offset = 7 + axis * 2;
        uint8_t ext = sample[17 + axis];
        ctx->accel_sample[axis] = signed20(sample[accel_offset + 1],
                                            sample[accel_offset], ext >> 4)
                                  * (ICM_ONE_G / 16384.0f);
        ctx->gyro_sample[axis] = signed20(sample[gyro_offset + 1],
                                           sample[gyro_offset], ext & 0x0f)
                                 * (ICM_RAD_PER_DEG / 131.0f);
    }

    /* Match PX4's chip-frame to FRD transform before board rotation. */
    ctx->accel_sample[1] = -ctx->accel_sample[1];
    ctx->accel_sample[2] = -ctx->accel_sample[2];
    ctx->gyro_sample[1] = -ctx->gyro_sample[1];
    ctx->gyro_sample[2] = -ctx->gyro_sample[2];
    icm45686_rotate_to_frd(ctx->accel_sample, ctx->id);
    icm45686_rotate_to_frd(ctx->gyro_sample, ctx->id);
    ctx->pending = 3;
    return RT_EOK;
}

static rt_size_t gyro_read(gyro_dev_t gyro, rt_off_t pos, void* data, rt_size_t size)
{
    icm45686_t* ctx = (icm45686_t*)gyro->parent.user_data;
    (void)pos;
    if (data == RT_NULL || size < 3 * sizeof(float)) {
        return 0;
    }
    if (!(ctx->pending & 1) && read_fifo(ctx) != RT_EOK) {
        return 0;
    }
    rt_memcpy(data, ctx->gyro_sample, 3 * sizeof(float));
    ctx->pending &= ~1;
    return 3 * sizeof(float);
}

static rt_size_t accel_read(accel_dev_t accel, rt_off_t pos, void* data, rt_size_t size)
{
    icm45686_t* ctx = (icm45686_t*)accel->parent.user_data;
    (void)pos;
    if (data == RT_NULL || size < 3 * sizeof(float)) {
        return 0;
    }
    if (!(ctx->pending & 2) && read_fifo(ctx) != RT_EOK) {
        return 0;
    }
    rt_memcpy(data, ctx->accel_sample, 3 * sizeof(float));
    ctx->pending &= ~2;
    return 3 * sizeof(float);
}

static const struct gyro_ops gyro_ops = {
    .gyro_config = RT_NULL,
    .gyro_control = RT_NULL,
    .gyro_read = gyro_read,
};

static const struct accel_ops accel_ops = {
    .accel_config = RT_NULL,
    .accel_control = RT_NULL,
    .accel_read = accel_read,
};

rt_err_t drv_icm45686_init(const char* spi_device_name, const char* gyro_device_name,
                            const char* accel_device_name, uint32_t dev_id)
{
    icm45686_t* ctx;
    struct rt_spi_configuration cfg = {
        .mode = RT_SPI_MODE_3 | RT_SPI_MSB,
        .data_width = 8,
        .max_hz = 7000000,
    };

    if (device_count >= ICM_MAX_DEVICES || dev_id >= ICM_MAX_DEVICES
        || spi_device_name == RT_NULL || gyro_device_name == RT_NULL
        || accel_device_name == RT_NULL) {
        return RT_EINVAL;
    }
    ctx = &devices[device_count];
    ctx->spi = rt_device_find(spi_device_name);
    if (ctx->spi == RT_NULL || ctx->spi->type != RT_Device_Class_SPIDevice) {
        return RT_ERROR;
    }
    RT_TRY(rt_spi_configure((struct rt_spi_device*)ctx->spi, &cfg));
    RT_TRY(rt_device_open(ctx->spi, RT_DEVICE_OFLAG_RDWR));
    RT_TRY(icm_start(ctx));
    ctx->id = (uint8_t)dev_id;

    ctx->gyro.ops = &gyro_ops;
    ctx->gyro.bus_type = GYRO_SPI_BUS_TYPE;
    ctx->gyro.bus_dev = ctx->spi;
    ctx->gyro.config.sample_rate_hz = 1600;
    ctx->gyro.config.gyro_range_dps = 4000;
    ctx->gyro.config.dlpf_freq_hz = 0;
    RT_TRY(hal_gyro_register(&ctx->gyro, gyro_device_name, RT_DEVICE_FLAG_RDWR, ctx));

    ctx->accel.ops = &accel_ops;
    ctx->accel.bus_type = ACCEL_SPI_BUS_TYPE;
    ctx->accel.bus_dev = ctx->spi;
    ctx->accel.config.sample_rate_hz = 1600;
    ctx->accel.config.acc_range_g = 32;
    ctx->accel.config.dlpf_freq_hz = 0;
    RT_TRY(hal_accel_register(&ctx->accel, accel_device_name, RT_DEVICE_FLAG_RDWR, ctx));
    ++device_count;
    return RT_EOK;
}
