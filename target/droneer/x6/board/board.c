/******************************************************************************
 * Copyright 2023 The Firmament Authors. All Rights Reserved.
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 * http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 *****************************************************************************/

#include <board.h>
#include <board_device.h>
#include <firmament.h>
#include <msh.h>
#include <shell.h>
#include <string.h>

#include "module/config/actuator_config.h"
#include "module/config/console_config.h"
#include "module/config/mavproxy_config.h"
#include "module/config/pilot_cmd_config.h"
#include "module/file_manager/file_manager.h"
#include "module/mavproxy/mavproxy.h"
#include "module/pmu/power_manager.h"
#include "module/sensor/sensor_gps.h"
#include "module/sensor/sensor_hub.h"
#include "module/sysio/actuator_cmd.h"
#include "module/sysio/auto_cmd.h"
#include "module/sysio/gcs_cmd.h"
#include "module/sysio/mission_data.h"
#include "module/sysio/pilot_cmd.h"
#include "module/system/statistic.h"
#include "module/task_manager/task_manager.h"
#include "module/toml/toml.h"
#include "module/utils/devmq.h"
#include "module/workqueue/workqueue_manager.h"

// Default Configuration
#include "default_config.h"

// Hardware Drivers
#include "drv_adc.h"
#include "drv_fdcan.h"
#include "drv_pwm.h"
#include "drv_gpio.h"
#include "drv_i2c.h"

#include "drv_sdio.h"
#include "drv_spi.h"
#include "drv_systick.h"
#include "drv_usart.h"
#include "hal/i2c/i2c.h"
#include "hal/spi/spi.h"
#include "hal/barometer/barometer.h"
#include "led.h"
#include "stm32h7xx_ll_i2c.h"
#include "usbd/drv_usbd_cdc.h"

// Sensor Drivers
#include "driver/airspeed/ms4525.h"
#include "driver/barometer/icp201xx.h"
#include "driver/gps/gps_ubx.h"
#include "driver/imu/icm45686.h"
#include "driver/mag/rm3100_i2c.h"
#include "driver/mtd/ramtron.h"
#include "driver/vision_flow/mtf_01.h"

// System Init
#include "module/param/param.h"
#include "module/system/systime.h"
#ifdef FMT_USING_SIH
    #include "model/plant/plant_interface.h"
#endif

const struct dfs_mount_tbl mnt_table_empty[] = {
    { NULL }
};

void SystemClock_Config(void);
fmt_err_t x6_heater_init(void);
int x6_temp_centi(unsigned id);
void PeriphCommonClock_Config(void);
void Error_Handler(void);

bool get_device_uid(uint32_t uid[3])
{
    uid[0] = LL_GetUID_Word0();
    uid[1] = LL_GetUID_Word1();
    uid[2] = LL_GetUID_Word2();

    return true;
}

static void MPU_Config(void)
{
    MPU_Region_InitTypeDef MPU_InitStruct = { 0 };

    /* Disable the MPU before configure */
    HAL_MPU_Disable();

    /* Configure the MPU attributes as WT for AXI SRAM */
    MPU_InitStruct.Enable = MPU_REGION_ENABLE;
    MPU_InitStruct.BaseAddress = 0x24000000;
    MPU_InitStruct.Size = MPU_REGION_SIZE_512KB;
    MPU_InitStruct.AccessPermission = MPU_REGION_FULL_ACCESS;
    MPU_InitStruct.IsBufferable = MPU_ACCESS_BUFFERABLE;
    MPU_InitStruct.IsCacheable = MPU_ACCESS_CACHEABLE;
    MPU_InitStruct.IsShareable = MPU_ACCESS_SHAREABLE;
    MPU_InitStruct.Number = MPU_REGION_NUMBER0;
    MPU_InitStruct.TypeExtField = MPU_TEX_LEVEL1;
    MPU_InitStruct.SubRegionDisable = 0x00;
    MPU_InitStruct.DisableExec = MPU_INSTRUCTION_ACCESS_DISABLE;
    HAL_MPU_ConfigRegion(&MPU_InitStruct);

    // MPU_REGION_NUMBER1 reserved for stack/heap override if needed

    /* Configure the MPU attributes as Device not cacheable
       for ETH DMA descriptors */
    MPU_InitStruct.Enable = MPU_REGION_ENABLE;
    MPU_InitStruct.BaseAddress = 0x30040000;
    MPU_InitStruct.Size = MPU_REGION_SIZE_256B;
    MPU_InitStruct.AccessPermission = MPU_REGION_FULL_ACCESS;
    MPU_InitStruct.IsBufferable = MPU_ACCESS_BUFFERABLE;
    MPU_InitStruct.IsCacheable = MPU_ACCESS_NOT_CACHEABLE;
    MPU_InitStruct.IsShareable = MPU_ACCESS_NOT_SHAREABLE;
    MPU_InitStruct.Number = MPU_REGION_NUMBER2;
    MPU_InitStruct.TypeExtField = MPU_TEX_LEVEL0;
    MPU_InitStruct.SubRegionDisable = 0x00;
    MPU_InitStruct.DisableExec = MPU_INSTRUCTION_ACCESS_ENABLE;

    HAL_MPU_ConfigRegion(&MPU_InitStruct);

    /* Configure the MPU attributes as Cacheable write through
       for LwIP RAM heap which contains the Tx buffers */
    MPU_InitStruct.Enable = MPU_REGION_ENABLE;
    MPU_InitStruct.BaseAddress = 0x30044000;
    MPU_InitStruct.Size = MPU_REGION_SIZE_16KB;
    MPU_InitStruct.AccessPermission = MPU_REGION_FULL_ACCESS;
    MPU_InitStruct.IsBufferable = MPU_ACCESS_NOT_BUFFERABLE;
    MPU_InitStruct.IsCacheable = MPU_ACCESS_CACHEABLE;
    MPU_InitStruct.IsShareable = MPU_ACCESS_NOT_SHAREABLE;
    MPU_InitStruct.Number = MPU_REGION_NUMBER3;
    MPU_InitStruct.TypeExtField = MPU_TEX_LEVEL0;
    MPU_InitStruct.SubRegionDisable = 0x00;
    MPU_InitStruct.DisableExec = MPU_INSTRUCTION_ACCESS_ENABLE;

    HAL_MPU_ConfigRegion(&MPU_InitStruct);

    /* Enable the MPU */
    HAL_MPU_Enable(MPU_PRIVILEGED_DEFAULT);
}

static void CPU_Config(void)
{
    __set_BASEPRI(0);

    /* The bootloader may jump here with interrupts still enabled in NVIC
       (e.g. Holybro Pixhawk6C-BL bootloader leaves TIM5 interrupt enabled).
       Disable and clear them, otherwise a stale interrupt ends up in
       Default_Handler once the peripheral clock is enabled again. */
    for (uint32_t i = 0; i < sizeof(NVIC->ICER) / sizeof(NVIC->ICER[0]); i++) {
        NVIC->ICER[i] = 0xFFFFFFFF;
        NVIC->ICPR[i] = 0xFFFFFFFF;
    }

    MPU_Config();

    /* Enable I-Cache */
    SCB_EnableICache();

    /* Enable D-Cache */
    // SCB_EnableDCache();
}

static void EnableSensorPower(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = { 0 };

    /* Enable GPIO Clocks */
    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_GPIOE_CLK_ENABLE();
    __HAL_RCC_GPIOF_CLK_ENABLE();
    __HAL_RCC_GPIOG_CLK_ENABLE();
    __HAL_RCC_GPIOI_CLK_ENABLE();

    /* Common Configuration */
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;

    /* Keep the ICM deselected throughout sensor power-up and SPI setup. */
    __HAL_RCC_GPIOH_CLK_ENABLE();
    HAL_GPIO_WritePin(SPI2_CS1_GPIO, SPI2_CS1_PIN, GPIO_PIN_SET);
    GPIO_InitStruct.Pin = SPI2_CS1_PIN;
    HAL_GPIO_Init(SPI2_CS1_GPIO, &GPIO_InitStruct);

    HAL_GPIO_WritePin(SPI3_CS1_GPIO, SPI3_CS1_PIN | GPIO_PIN_8, GPIO_PIN_SET);
    GPIO_InitStruct.Pin = SPI3_CS1_PIN | GPIO_PIN_8;
    HAL_GPIO_Init(SPI3_CS1_GPIO, &GPIO_InitStruct);
    /* Select 3.3 V PWM level. */
    HAL_GPIO_WritePin(GPIOG, GPIO_PIN_6, GPIO_PIN_RESET);
    GPIO_InitStruct.Pin = GPIO_PIN_6;
    HAL_GPIO_Init(GPIOG, &GPIO_InitStruct);

    /* Power the third IMU rail, keep its unused SPI1 CS inactive. */
    HAL_GPIO_WritePin(GPIOI, GPIO_PIN_9 | GPIO_PIN_11, GPIO_PIN_SET);
    GPIO_InitStruct.Pin = GPIO_PIN_9 | GPIO_PIN_11;
    HAL_GPIO_Init(GPIOI, &GPIO_InitStruct);
    /* Power IMU1, IMU2 and internal sensors before bus probing. */
    GPIO_InitStruct.Pin = GPIO_PIN_4;
    HAL_GPIO_Init(GPIOF, &GPIO_InitStruct);
    HAL_GPIO_WritePin(GPIOF, GPIO_PIN_4, GPIO_PIN_SET);
    GPIO_InitStruct.Pin = GPIO_PIN_7;
    HAL_GPIO_Init(GPIOE, &GPIO_InitStruct);
    HAL_GPIO_WritePin(GPIOE, GPIO_PIN_7, GPIO_PIN_SET);
    /* Cold-start the shared U7/U8 rail, including on a warm FMU reboot. */
    HAL_GPIO_WritePin(GPIOG, GPIO_PIN_8, GPIO_PIN_RESET);
    GPIO_InitStruct.Pin = GPIO_PIN_8;
    HAL_GPIO_Init(GPIOG, &GPIO_InitStruct);
    for (volatile uint32_t i = 0; i < 4000000; ++i) { __NOP(); }
    HAL_GPIO_WritePin(GPIOG, GPIO_PIN_8, GPIO_PIN_SET);
    /* SD card supply and both active-low peripheral 5 V enables. */
    GPIO_InitStruct.Pin = GPIO_PIN_13;
    HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_SET);
    GPIO_InitStruct.Pin = GPIO_PIN_4 | GPIO_PIN_10;
    HAL_GPIO_Init(GPIOG, &GPIO_InitStruct);
    HAL_GPIO_WritePin(GPIOG, GPIO_PIN_4 | GPIO_PIN_10, GPIO_PIN_RESET);
    /* Power rail stabilization delay - 100ms at 480MHz */
    for (volatile uint32_t i = 0; i < 24000000; i++) {
        __NOP();
    }
}

void bsp_early_initialize(void)
{
    /* CPU config */
    CPU_Config();

    /* Manually zero SPI handles to ensure clean state */
    extern SPI_HandleTypeDef hspi2, hspi3, hspi5;
    memset(&hspi2, 0, sizeof(hspi2));
    memset(&hspi3, 0, sizeof(hspi3));
    memset(&hspi5, 0, sizeof(hspi5));

    /* The linker reserves stack and SD/UART DMA storage below the heap. */
    rt_system_heap_init((void*)SYSTEM_FREE_MEM_BEGIN, (void*)SYSTEM_FREE_MEM_END);

    /* HAL library initialization */
    HAL_Init();

    /* initialize simple LED GPIOs immediately so boot failures show red */
    led_early_init();

    /* System clock initialization */
    SystemClock_Config();
    PeriphCommonClock_Config();

    /* gpio driver init */
    RT_CHECK(drv_gpio_init());

    /* usart driver init */
    RT_CHECK(drv_usart_init());

    /* init console to enable console output */
    FMT_CHECK(console_init());

    /* systick driver init */
    RT_CHECK(drv_systick_init());

    /* early debug info */
    console_println("FMT Droneer X6 Booting...");

    /* Active-low green stays off until the end of BSP startup. */
    GPIO_InitTypeDef green = { .Pin = GPIO_PIN_4, .Mode = GPIO_MODE_OUTPUT_OD,
                               .Pull = GPIO_NOPULL, .Speed = GPIO_SPEED_FREQ_LOW };
    HAL_GPIO_WritePin(GPIOE, GPIO_PIN_4, GPIO_PIN_SET);
    HAL_GPIO_Init(GPIOE, &green);

    /* Enable sensor power BEFORE initializing SPI */
    EnableSensorPower();

    extern void x6_bus_check(void);
    x6_bus_check();
    /* i2c driver init */
    RT_CHECK(drv_i2c_init());

    /* spi driver init */
    RT_CHECK(drv_spi_init());

    RT_CHECK(drv_pwm_init());

    RT_CHECK(drv_fdcan_init());

    /* system statistic module */
    FMT_CHECK(sys_stat_init());
}

/* this function will be called after rtos start, which is in thread context */
/* Keep a bounded report available after USB enumeration. */
static struct {
    const char* name;
    int result;
    rt_uint32_t free_heap;
} stages[32];
static unsigned stage_count;

static int record(const char* name, int result)
{
    rt_uint32_t total, used, peak;
    rt_memory_info(&total, &used, &peak);
    if (stage_count < sizeof(stages) / sizeof(stages[0])) {
        stages[stage_count].name = name;
        stages[stage_count].result = result;
        stages[stage_count++].free_heap = total - used;
    }
    console_printf("[X6] %s rc=%d free=%u\n", name, result, total - used);
    if (result != 0) {
        led_force_red();
    }
    return result;
}

/* Sample zero is a dummy read. Only subsequent samples qualify the ID.
 * Never retry device registration after a partial driver initialization. */
static struct {
    rt_err_t rc;
    uint8_t id;
} icm_probe[2][4];
static unsigned icm_reads[2];

#if !defined(FMT_USING_SIH) && !defined(FMT_USING_HIL)
static rt_err_t init_imu(unsigned slot)
{
    const char* name = slot ? "spi3_dev1" : "spi2_dev1";
    rt_device_t spi = rt_device_find(name);
    if (!spi)
        return -RT_ERROR;

    struct rt_spi_configuration cfg = {
        .data_width = 8, .mode = RT_SPI_MODE_3 | RT_SPI_MSB, .max_hz = 2000000
    };
    RT_TRY(rt_spi_configure((struct rt_spi_device*)spi, &cfg));
    RT_TRY(rt_device_open(spi, RT_DEVICE_OFLAG_RDWR));
    rt_err_t result = RT_ENOSYS;
    for (unsigned i = 0; i < sizeof(icm_probe[slot]) / sizeof(icm_probe[slot][0]); i++) {
        if (i)
            rt_thread_mdelay(10);
        icm_probe[slot][i].rc = spi_read_reg8(spi, 0x72, &icm_probe[slot][i].id);
        icm_reads[slot]++;
        result = icm_probe[slot][i].rc;
        if (result == RT_EOK) {
            if (i && icm_probe[slot][i].id == 0xe9)
                break;
            result = RT_ENOSYS;
        }
    }
    RT_TRY(rt_device_close(spi));
    if (result != RT_EOK)
        return result;

    /* The stock driver independently verifies WHO_AM_I before writing. */
    return drv_icm45686_init(name, slot ? "gyro1" : "gyro0", slot ? "accel1" : "accel0", slot);
}
#endif

static uint32_t sd_error, sd_blocks;
static int mount_errno;

static uint8_t fram_id[9];
static int fram_probe_rc;
static struct {
    uint8_t id, version;
    int rc;
    int pressure, temp_centi;
} bars[2];

/* Separate a bus failure from a part mismatch. Read-only startup probes. */
static int probe_fram(void)
{
    rt_device_t dev = rt_device_find("spi5_dev1");
    if (!dev)
        return -RT_ERROR;
    struct rt_spi_configuration cfg = {
        .data_width = 8, .mode = RT_SPI_MODE_3 | RT_SPI_MSB, .max_hz = 2000000
    };
    RT_TRY(rt_spi_configure((struct rt_spi_device*)dev, &cfg));
    RT_TRY(rt_device_open(dev, RT_DEVICE_OFLAG_RDWR));
    for (int i = 0; i < 3; ++i) {
        fram_probe_rc = spi_read_multi_reg8(dev, 0x9f, fram_id, sizeof(fram_id));
        if (i && !fram_probe_rc && fram_id[0] != 0 && fram_id[0] != 0xff)
            break;
        rt_thread_mdelay(2);
    }
    RT_TRY(rt_device_close(dev));
    return fram_probe_rc;
}

static int probe_baro(unsigned index, const char* bus, const char* name)
{
    rt_device_t dev = rt_device_find(bus);
    if (!dev)
        return -RT_ERROR;
    RT_TRY(rt_device_open(dev, RT_DEVICE_OFLAG_RDWR));
    uint8_t dummy;
    for (int i = 0; i < 4; ++i) {
        bars[index].rc = i2c_read_reg(dev, 0x0c, &bars[index].id);
        if (!bars[index].rc) {
            i2c_read_reg(dev, 0, &dummy);
            bars[index].rc = i2c_read_reg(dev, 0xd3, &bars[index].version);
            i2c_read_reg(dev, 0, &dummy);
            if (!bars[index].rc && bars[index].id == 0x63)
                break;
        }
        rt_thread_mdelay(5);
    }
    RT_TRY(rt_device_close(dev));
    if (bars[index].rc)
        return bars[index].rc;
    if (bars[index].id != 0x63)
        return RT_ENOSYS;
    return drv_icp201xx_init(bus, name);
}

/* FIR startup transient: discard at least 14 pressure samples per part.
 * Each successful report drains one or more FIFO packets. Poll both buses
 * in parallel so the other FIFO cannot overflow while waiting for the first. */
static void settle_barometers(int result[2])
{
    static const char* const names[] = { "barometer", "baro2" };
    rt_device_t dev[2] = { RT_NULL, RT_NULL };
    unsigned discard[2] = { 14, 14 };
    unsigned pending = 0;
    for (unsigned i = 0; i < 2; i++) {
        if (result[i] != RT_EOK)
            continue;
        dev[i] = rt_device_find(names[i]);
        if (!dev[i] || rt_device_open(dev[i], RT_DEVICE_OFLAG_RDONLY) != RT_EOK) {
            result[i] = -RT_ERROR;
            dev[i] = RT_NULL;
            continue;
        }
        result[i] = -RT_ETIMEOUT;
        pending++;
    }

    uint32_t start = systime_now_ms();
    while (pending && systime_now_ms() - start < 1500U) {
        rt_thread_mdelay(5);
        for (unsigned i = 0; i < 2; i++) {
            baro_report_t report;
            if (!dev[i] || result[i] == RT_EOK)
                continue;
            if (rt_device_read(dev[i], BARO_RD_REPORT, &report, sizeof(report)) != sizeof(report))
                continue;
            if (discard[i]) {
                discard[i]--;
                continue;
            }
            if (report.pressure_Pa > 30000 && report.pressure_Pa < 120000) {
                bars[i].pressure = (int)report.pressure_Pa;
                bars[i].temp_centi = (int)(report.temperature_deg * 100);
                result[i] = RT_EOK;
                pending--;
            }
        }
    }
    for (unsigned i = 0; i < 2; i++) {
        if (dev[i])
            rt_device_close(dev[i]);
        record(i ? "baro1 settled" : "baro0 settled", result[i]);
    }
}

static int x6_diag(int argc, char** argv)
{
#ifdef FMT_X6_AUTO_IO
    extern void x6_io_report(void);
    x6_io_report();
#else
    console_printf("Droneer X6 ICM45686 WHO_AM_I expected=0xe9\n");
#endif
    console_printf("IMU centiC %d %d (-9999 stale) heater enable=%d\n", x6_temp_centi(0), x6_temp_centi(1), PARAM_GET_UINT8(X6_HEAT, X6_HEAT_EN));
    for (unsigned slot = 0; slot < 2; slot++) {
        for (unsigned i = 0; i < icm_reads[slot]; i++) {
            if (icm_probe[slot][i].rc == RT_EOK)
                console_printf("SPI%u %s %u id=0x%02x\n", slot + 2, i ? "probe" : "warmup", i,
                               (unsigned)icm_probe[slot][i].id);
            else
                console_printf("SPI%u read %u error=%d\n", slot + 2, i, (int)icm_probe[slot][i].rc);
        }
    }
    extern int x6_ack[6];
    extern unsigned x6_pull;
    console_printf("GPIO D1D0=%x PG8=%u ACK 20/50/63/64/76/77=%d %d %d %d %d %d\n",
        x6_pull, (GPIOG->IDR>>8)&1U, x6_ack[0], x6_ack[1], x6_ack[2], x6_ack[3], x6_ack[4], x6_ack[5]);
    extern unsigned sd_idle[2], sd_fail_cmd[2], sd_busy_ms, x6_i2c4_fault[2];
    console_printf("D1D0=%x,%x cmds=%u,%u busy=%u i2c4=%x,%x\n", sd_idle[0], sd_idle[1],
        sd_fail_cmd[0], sd_fail_cmd[1], sd_busy_ms, x6_i2c4_fault[0], x6_i2c4_fault[1]);
    console_printf("SD cmd=%u sta=%x PC13=%u CMD=%u D0123=%u%u%u%u clk=%x\n",
        SDMMC2->CMD & 63U, SDMMC2->STA, (GPIOC->IDR>>13)&1U, (GPIOD->IDR>>7)&1U,
        (GPIOB->IDR>>14)&1U, (GPIOB->IDR>>15)&1U, (GPIOG->IDR>>11)&1U,
        (GPIOB->IDR>>4)&1U, SDMMC2->CLKCR);
    console_printf("SD HAL=0x%08x blocks=%u mount_errno=%d\n", (unsigned)sd_error, (unsigned)sd_blocks, mount_errno);
    console_printf("FRAM RDID rc=%d", fram_probe_rc);
    for (unsigned i = 0; i < sizeof(fram_id); ++i)
        console_printf(" %02x", (unsigned)fram_id[i]);
    console_printf("\n");
    for (unsigned i = 0; i < 2; ++i)
        console_printf("baro%u probe=%d id=%02x ver=%02x Pa=%d centiC=%d\n",
                       i, bars[i].rc, (unsigned)bars[i].id, (unsigned)bars[i].version,
                       bars[i].pressure, bars[i].temp_centi);
    for (unsigned i = 0; i < stage_count; i++) {
        console_printf("%s rc=%d free=%u\n", stages[i].name, stages[i].result, stages[i].free_heap);
    }
    return 0;
}
MSH_CMD_EXPORT(x6_diag, Show Droneer X6 startup results);

static int read_first_sector(rt_device_t dev)
{
    if (!dev)
        return -RT_ERROR;
    static uint32_t sector[512 / sizeof(uint32_t)];
    RT_TRY(rt_device_open(dev, RT_DEVICE_OFLAG_RDONLY));
    rt_size_t count = rt_device_read(dev, 0, sector, 1);
    RT_TRY(rt_device_close(dev));
    return count == 1 ? RT_EOK : -RT_EIO;
}

static void storage_init(void)
{
    int fs = record("DFS", file_manager_init(mnt_table_empty));
    if (record("SD register", drv_sdio_init()) == RT_EOK) {
        rt_device_t sd = rt_device_find("sd0");
        if (record("SD init", sd ? rt_device_init(sd) : -RT_ERROR) == RT_EOK) {
            SD_HandleTypeDef* handle = sd->user_data;
            sd_blocks = handle->SdCard.LogBlockNbr;
            if (record("SD read LBA0", read_first_sector(sd)) == RT_EOK && fs == FMT_EOK) {
                int rc = dfs_mount("sd0", "/", "elm", 0, RT_NULL);
                if (rc)
                    mount_errno = rt_get_errno();
                record("SD FAT mount", rc);
            }
        }
        if (sd)
            sd_error = HAL_SD_GetError((SD_HandleTypeDef*)sd->user_data);
    }
    if (record("SPI5 probe", probe_fram()) == RT_EOK &&
        record("FRAM", drv_ramtron_init("spi5_dev1")) == RT_EOK)
        record("FRAM read", read_first_sector(rt_device_find("mtdblk0")));
}

void bsp_initialize(void)
{
    /* system time module init */
    FMT_CHECK(systime_init());

    /* init uMCN */
    FMT_CHECK(mcn_init());

    /* create workqueue */
    FMT_CHECK(workqueue_manager_init());

    record("USB CDC", drv_usb_cdc_init());
    storage_init();
#ifdef FMT_X6_AUTO_IO
    extern void x6_io_startup(void);
    x6_io_startup();  /* exclusive USART6 access before FMTIO/DMA opens it */
#endif

    /* init parameter system */
    FMT_CHECK(record("parameters", param_init()));

    /* init mavproxy */
    FMT_CHECK(record("MAVProxy", mavproxy_init()));

    /* init ADC driver */
    record("ADC", drv_adc_init());

    /* allow some time for sensors to power up */
    rt_thread_mdelay(100);

#if defined(FMT_USING_SIH) || defined(FMT_USING_HIL)
    FMT_CHECK(advertise_sensor_imu(0));
    FMT_CHECK(advertise_sensor_mag(0));
    FMT_CHECK(advertise_sensor_baro(0));
    FMT_CHECK(advertise_sensor_gps(0));
    FMT_CHECK(advertise_sensor_airspeed(0));
    FMT_CHECK(advertise_sensor_optflow(0));
    FMT_CHECK(advertise_sensor_rangefinder(0));
#else
    if (record("ICM45686 SPI2", init_imu(0)) == RT_EOK)
        record("IMU0 hub", register_sensor_imu("gyro0", "accel0", 0));
    if (record("ICM45686 SPI3", init_imu(1)) == RT_EOK)
        record("IMU1 hub", register_sensor_imu("gyro1", "accel1", 1));
    int baro_rc[2];
    baro_rc[0] = record("ICP201xx I2C4 0x63", probe_baro(0, "i2c4_dev2", "barometer"));
    if (baro_rc[0] != RT_EOK && bars[0].id != 0x63)
        baro_rc[0] = record("ICP201xx I2C4 0x64", probe_baro(0, "baro_alt", "barometer"));
    baro_rc[1] = record("ICP201xx I2C2 0x63", probe_baro(1, "i2c2_baro", "baro2"));
    settle_barometers(baro_rc);
    if (baro_rc[0] == RT_EOK || baro_rc[1] == RT_EOK)
        record("baro hub", register_sensor_barometer(baro_rc[0] == RT_EOK ? "barometer" : "baro2"));
    if (record("RM3100", drv_rm3100_i2c_init("i2c4_dev1", "mag0", 0)) == RT_EOK)
        record("mag hub", register_sensor_mag("mag0", 0));
#endif

    /* init finsh */
    finsh_system_init();

    /* Mount finsh to console after finsh system init */
    FMT_CHECK(console_enable_input());
}

void bsp_post_initialize(void)
{
    FMT_CHECK(record("built-in config", bsp_parse_toml_sysconfig(toml_parse_config_string(default_conf))));

    /* init gnss */
    FMT_CHECK(gnss_init());

    /* init rc */
    FMT_CHECK(pilot_cmd_init());

    /* init gcs */
    FMT_CHECK(gcs_cmd_init());

    /* init auto command */
    FMT_CHECK(auto_cmd_init());

    /* init mission data */
    FMT_CHECK(mission_data_init());

    /* Map control outputs to FMU AUX. */
    FMT_CHECK(actuator_init());

    /* start device message queue work */
    FMT_CHECK(devmq_start_work());

    /* init led control */
    FMT_CHECK(led_control_init());

    bsp_show_information();
    HAL_GPIO_WritePin(GPIOE, GPIO_PIN_4, GPIO_PIN_RESET);
    record("heater", x6_heater_init());
    record("BSP ready", 0);
    x6_diag(0, NULL);

}

/**
 * This function will initial STM32 board.
 */
void rt_hw_board_init()
{
    bsp_early_initialize();
}

void SystemClock_Config(void)
{
    RCC_OscInitTypeDef RCC_OscInitStruct = { 0 };
    RCC_ClkInitTypeDef RCC_ClkInitStruct = { 0 };

    /** Supply configuration update enable
     */
    HAL_PWREx_ConfigSupply(PWR_LDO_SUPPLY);

    /** Configure the main internal regulator output voltage
     */
    __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE0);

    while (!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY)) { }

    /** Initializes the RCC Oscillators according to the specified parameters
     * in the RCC_OscInitTypeDef structure.
     */
    RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI | RCC_OSCILLATORTYPE_HSE;
    RCC_OscInitStruct.HSEState = RCC_HSE_ON;
    RCC_OscInitStruct.HSIState = RCC_HSI_DIV2;
    RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
    RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
    RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
    RCC_OscInitStruct.PLL.PLLM = 4;
    RCC_OscInitStruct.PLL.PLLN = 240;
    RCC_OscInitStruct.PLL.PLLP = 2;
    RCC_OscInitStruct.PLL.PLLQ = 8;
    RCC_OscInitStruct.PLL.PLLR = 2;
    RCC_OscInitStruct.PLL.PLLRGE = RCC_PLL1VCIRANGE_2;
    RCC_OscInitStruct.PLL.PLLVCOSEL = RCC_PLL1VCOWIDE;
    RCC_OscInitStruct.PLL.PLLFRACN = 0;
    if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK) {
        Error_Handler();
    }

    /** Initializes the CPU, AHB and APB buses clocks
     */
    RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK
        | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2
        | RCC_CLOCKTYPE_D3PCLK1 | RCC_CLOCKTYPE_D1PCLK1;
    RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
    RCC_ClkInitStruct.SYSCLKDivider = RCC_SYSCLK_DIV1;
    RCC_ClkInitStruct.AHBCLKDivider = RCC_HCLK_DIV2;
    RCC_ClkInitStruct.APB3CLKDivider = RCC_APB3_DIV2;
    RCC_ClkInitStruct.APB1CLKDivider = RCC_APB1_DIV2;
    RCC_ClkInitStruct.APB2CLKDivider = RCC_APB2_DIV2;
    RCC_ClkInitStruct.APB4CLKDivider = RCC_APB4_DIV2;

    if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK) {
        Error_Handler();
    }

    /** Enables the Clock Security System
     */
    HAL_RCC_EnableCSS();
}

void PeriphCommonClock_Config(void)
{
    RCC_PeriphCLKInitTypeDef PeriphClkInitStruct = { 0 };

    /** Initializes the peripherals clock
     */
    PeriphClkInitStruct.PeriphClockSelection = RCC_PERIPHCLK_USB | RCC_PERIPHCLK_FDCAN | RCC_PERIPHCLK_CKPER | RCC_PERIPHCLK_USART3 | RCC_PERIPHCLK_I2C123 | RCC_PERIPHCLK_I2C4;

    /* Configure USART3 clock source to PCLK1 (APB1)
     * APB1 = 120MHz (HCLK 240MHz / 2)
     * This ensures correct baud rate calculation
     */
    PeriphClkInitStruct.Usart234578ClockSelection = RCC_USART234578CLKSOURCE_D2PCLK1;

    /* Configure I2C clock sources */
    PeriphClkInitStruct.I2c123ClockSelection = RCC_I2C123CLKSOURCE_D2PCLK1; /* I2C1, I2C2, I2C3 */
    /* Use D3PCLK1 (alias PCLK4) for I2C4 - use HAL-defined macro */
    PeriphClkInitStruct.I2c4ClockSelection = RCC_I2C4CLKSOURCE_D3PCLK1; /* I2C4 -> D3PCLK1 (PCLK4) */

    /* Configure PLL3 for USB: 48MHz = HSE(16MHz) / PLL3M(4) * PLL3N(48) / PLL3Q(4) */
    PeriphClkInitStruct.PLL3.PLL3M = 4;
    PeriphClkInitStruct.PLL3.PLL3N = 48;
    PeriphClkInitStruct.PLL3.PLL3P = 2;
    PeriphClkInitStruct.PLL3.PLL3Q = 4; /* USB clock: 48MHz */
    PeriphClkInitStruct.PLL3.PLL3R = 2;
    PeriphClkInitStruct.PLL3.PLL3RGE = RCC_PLL3VCIRANGE_2;
    PeriphClkInitStruct.PLL3.PLL3VCOSEL = RCC_PLL3VCOWIDE;
    PeriphClkInitStruct.PLL3.PLL3FRACN = 0;
    PeriphClkInitStruct.UsbClockSelection = RCC_USBCLKSOURCE_PLL3;

    /* PLL2 for FDCAN */
    PeriphClkInitStruct.PLL2.PLL2M = 1;
    PeriphClkInitStruct.PLL2.PLL2N = 10;
    PeriphClkInitStruct.PLL2.PLL2P = 2;
    PeriphClkInitStruct.PLL2.PLL2Q = 2;
    PeriphClkInitStruct.PLL2.PLL2R = 2;
    PeriphClkInitStruct.PLL2.PLL2RGE = RCC_PLL2VCIRANGE_3;
    PeriphClkInitStruct.PLL2.PLL2VCOSEL = RCC_PLL2VCOMEDIUM;
    PeriphClkInitStruct.PLL2.PLL2FRACN = 0;
    PeriphClkInitStruct.CkperClockSelection = RCC_CLKPSOURCE_HSI;
    PeriphClkInitStruct.FdcanClockSelection = RCC_FDCANCLKSOURCE_PLL2;
    if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInitStruct) != HAL_OK) {
        Error_Handler();
    }
}

void Error_Handler(void)
{
    __disable_irq();
    /* attempt to indicate fatal error via LED */
    led_force_red();
    while (1) {
    }
}
