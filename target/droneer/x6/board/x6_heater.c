#include <firmament.h>
#include "board.h"
#include "module/param/param.h"
#include "module/heater/heater_controller.h"
#include "stm32h7xx_ll_rcc.h"

static param_t heat_params[] = { PARAM_UINT8(X6_HEAT_EN, 0) };
PARAM_GROUP_DEFINE(X6_HEAT, heat_params);

/* Read only the existing high-resolution FIFO stream. No second SPI owner. */
static volatile struct { int16_t raw; rt_tick_t tick; uint8_t valid; } samples[2];
void icm45686_fifo_temperature(uint8_t id, int16_t raw)
{
    if (id > 1) return;
    rt_base_t key = rt_hw_interrupt_disable();
    samples[id].raw = raw;
    samples[id].tick = rt_tick_get();
    samples[id].valid = raw != INT16_MIN;
    rt_hw_interrupt_enable(key);
}

int x6_temp_centi(unsigned id)
{
    if (id > 1) return -9999;
    rt_base_t key = rt_hw_interrupt_disable();
    int raw = samples[id].raw;
    int fresh = samples[id].valid && rt_tick_get() - samples[id].tick < RT_TICK_PER_SECOND / 10;
    rt_hw_interrupt_enable(key);
    return fresh ? 2500 + raw * 100 / 128 : -9999;
}

static fmt_err_t read_temp(float *out, void *arg)
{
    int a = x6_temp_centi(0), b = x6_temp_centi(1);
    if (PARAM_GET_UINT8(X6_HEAT, X6_HEAT_EN) != 1 || a < -2000 || b < -2000 ||
        a >= 4000 || b >= 4000 || a-b > 500 || b-a > 500)
        return FMT_ERROR;
    *out = (a > b ? a : b) * 0.01f;
    return FMT_EOK;
}

/* PB10 TIM2_CH3, active high. PWM2 one-shot ends low even on a stalled queue. */
static fmt_err_t set_heat(float duty, uint32_t period, void *arg)
{
    TIM2->CR1 = TIM_CR1_OPM;
    TIM2->CNT = 0;
    float temp;
    if (!(duty > 0) || period != 100 || read_temp(&temp, NULL) != FMT_EOK)
        return FMT_EOK;
    uint32_t us = (uint32_t)((duty > 0.20f ? 0.20f : duty) * 100000.f);
    if (us) {
        TIM2->ARR = us;
        TIM2->EGR = TIM_EGR_UG;
        TIM2->CR1 = TIM_CR1_OPM | TIM_CR1_CEN;
    }
    return FMT_EOK;
}

fmt_err_t x6_heater_init(void)
{
    LL_RCC_ClocksTypeDef clocks;
    LL_RCC_GetSystemClocksFreq(&clocks);
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_TIM2_CLK_ENABLE();
    __HAL_RCC_TIM2_FORCE_RESET();
    __HAL_RCC_TIM2_RELEASE_RESET();
    TIM2->PSC = clocks.PCLK1_Frequency * 2U / 1000000U - 1U;
    TIM2->CCR3 = 1;
    TIM2->CCMR2 = TIM_CCMR2_OC3M_0 | TIM_CCMR2_OC3M_1 | TIM_CCMR2_OC3M_2;
    TIM2->CCER = TIM_CCER_CC3E;
    GPIO_InitTypeDef gpio = { .Pin = GPIO_PIN_10, .Mode = GPIO_MODE_AF_PP,
        .Pull = GPIO_PULLDOWN, .Alternate = GPIO_AF1_TIM2 };
    HAL_GPIO_Init(GPIOB, &gpio);
    heater_controller_config_t cfg = {
        .name = "x6_heat", .workqueue_name = "wq:hp_work",
        .params = { .target_temp_deg_C = 40.f, .ff = 0, .kp = .04f, .ki = .0005f,
            .integral_limit = .05f, .control_period_ms = 100, .status_period_ms = 1000 },
        .read_temperature = read_temp, .set_power = set_heat
    };
    return heater_controller_init(&cfg);
}
