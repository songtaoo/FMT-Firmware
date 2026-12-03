/* Droneer X6 FMU PWM outputs: TIM5 (1-4), TIM4 (5-6), TIM12 (7-8). */
#include <firmament.h>
#include "hal/actuator/actuator.h"
#include "stm32h7xx_ll_rcc.h"
#include "stm32h7xx_ll_tim.h"

#define PWM_CHANNELS 8
#define TIMER_HZ 3000000U

static uint16_t pwm_freq = 50;
static uint16_t pwm_value[PWM_CHANNELS];

static TIM_TypeDef* const timers[PWM_CHANNELS] = {
    TIM5, TIM5, TIM5, TIM5, TIM4, TIM4, TIM12, TIM12
};
static const uint32_t channels[PWM_CHANNELS] = {
    LL_TIM_CHANNEL_CH4, LL_TIM_CHANNEL_CH3, LL_TIM_CHANNEL_CH2, LL_TIM_CHANNEL_CH1,
    LL_TIM_CHANNEL_CH2, LL_TIM_CHANNEL_CH3, LL_TIM_CHANNEL_CH1, LL_TIM_CHANNEL_CH2
};

static void pwm_gpio_init(void)
{
    LL_GPIO_InitTypeDef gpio = { 0 };
    LL_AHB4_GRP1_EnableClock(LL_AHB4_GRP1_PERIPH_GPIOI);
    LL_AHB4_GRP1_EnableClock(LL_AHB4_GRP1_PERIPH_GPIOH);
    LL_AHB4_GRP1_EnableClock(LL_AHB4_GRP1_PERIPH_GPIOD);
    gpio.Mode = LL_GPIO_MODE_ALTERNATE;
    gpio.Speed = LL_GPIO_SPEED_FREQ_LOW;
    gpio.OutputType = LL_GPIO_OUTPUT_PUSHPULL;
    gpio.Pull = LL_GPIO_PULL_NO;
    gpio.Alternate = LL_GPIO_AF_2;
    gpio.Pin = LL_GPIO_PIN_0;
    LL_GPIO_Init(GPIOI, &gpio);
    gpio.Pin = LL_GPIO_PIN_12 | LL_GPIO_PIN_11 | LL_GPIO_PIN_10 | LL_GPIO_PIN_6 | LL_GPIO_PIN_9;
    LL_GPIO_Init(GPIOH, &gpio);
    gpio.Pin = LL_GPIO_PIN_13 | LL_GPIO_PIN_14;
    LL_GPIO_Init(GPIOD, &gpio);
}

static void pwm_timer_init(void)
{
    LL_RCC_ClocksTypeDef clocks;
    LL_TIM_InitTypeDef tim = { 0 };
    LL_TIM_OC_InitTypeDef oc = { 0 };

    LL_APB1_GRP1_EnableClock(LL_APB1_GRP1_PERIPH_TIM5);
    LL_APB1_GRP1_EnableClock(LL_APB1_GRP1_PERIPH_TIM4);
    LL_APB1_GRP1_EnableClock(LL_APB1_GRP1_PERIPH_TIM12);
    LL_RCC_GetSystemClocksFreq(&clocks);
    tim.Prescaler = (clocks.PCLK1_Frequency * 2U) / TIMER_HZ - 1U;
    tim.CounterMode = LL_TIM_COUNTERMODE_UP;
    tim.Autoreload = TIMER_HZ / pwm_freq - 1U;
    tim.ClockDivision = LL_TIM_CLOCKDIVISION_DIV1;
    LL_TIM_Init(TIM5, &tim);
    LL_TIM_Init(TIM4, &tim);
    LL_TIM_Init(TIM12, &tim);

    oc.OCMode = LL_TIM_OCMODE_PWM1;
    oc.OCState = LL_TIM_OCSTATE_DISABLE;
    oc.OCNState = LL_TIM_OCSTATE_DISABLE;
    oc.CompareValue = 0;
    oc.OCPolarity = LL_TIM_OCPOLARITY_HIGH;
    oc.OCNPolarity = LL_TIM_OCPOLARITY_HIGH;
    oc.OCIdleState = LL_TIM_OCIDLESTATE_LOW;
    oc.OCNIdleState = LL_TIM_OCIDLESTATE_LOW;
    for (unsigned i = 0; i < PWM_CHANNELS; i++) {
        LL_TIM_OC_Init(timers[i], channels[i], &oc);
        LL_TIM_OC_EnablePreload(timers[i], channels[i]);
    }
    LL_TIM_EnableARRPreload(TIM5);
    LL_TIM_EnableARRPreload(TIM4);
    LL_TIM_EnableARRPreload(TIM12);
}

static void write_channel(unsigned i, uint16_t value)
{
    uint32_t compare = (TIMER_HZ / 1000000U) * (uint32_t)value;
    switch (channels[i]) {
    case LL_TIM_CHANNEL_CH1: LL_TIM_OC_SetCompareCH1(timers[i], compare); break;
    case LL_TIM_CHANNEL_CH2: LL_TIM_OC_SetCompareCH2(timers[i], compare); break;
    case LL_TIM_CHANNEL_CH3: LL_TIM_OC_SetCompareCH3(timers[i], compare); break;
    case LL_TIM_CHANNEL_CH4: LL_TIM_OC_SetCompareCH4(timers[i], compare); break;
    }
    pwm_value[i] = value;
}

static rt_err_t pwm_config(actuator_dev_t dev, const struct actuator_configure* cfg)
{
    uint16_t freq = cfg->pwm_config.pwm_freq;
    if (freq < 50 || freq > 400) return RT_EINVAL;
    pwm_freq = freq;
    LL_TIM_SetAutoReload(TIM5, TIMER_HZ / freq - 1U);
    LL_TIM_SetAutoReload(TIM4, TIMER_HZ / freq - 1U);
    LL_TIM_SetAutoReload(TIM12, TIMER_HZ / freq - 1U);
    for (unsigned i = 0; i < PWM_CHANNELS; i++) write_channel(i, pwm_value[i]);
    dev->config = *cfg;
    return RT_EOK;
}

static rt_err_t pwm_control(actuator_dev_t dev, int cmd, void* arg)
{
    (void)dev;
    (void)arg;
    if (cmd == ACT_CMD_CHANNEL_ENABLE) {
        for (unsigned i = 0; i < PWM_CHANNELS; i++) write_channel(i, 1000);
        LL_TIM_EnableCounter(TIM5);
        LL_TIM_EnableCounter(TIM4);
        LL_TIM_EnableCounter(TIM12);
        for (unsigned i = 0; i < PWM_CHANNELS; i++) LL_TIM_CC_EnableChannel(timers[i], channels[i]);
    } else if (cmd == ACT_CMD_CHANNEL_DISABLE) {
        for (unsigned i = 0; i < PWM_CHANNELS; i++) LL_TIM_CC_DisableChannel(timers[i], channels[i]);
        LL_TIM_DisableCounter(TIM5);
        LL_TIM_DisableCounter(TIM4);
        LL_TIM_DisableCounter(TIM12);
    } else {
        return RT_EINVAL;
    }
    return RT_EOK;
}

static rt_size_t pwm_read(actuator_dev_t dev, rt_uint16_t sel, rt_uint16_t* values, rt_size_t size)
{
    (void)dev;
    rt_size_t n = 0;
    for (unsigned i = 0; i < PWM_CHANNELS && n < size; i++) {
        if (sel & (1U << i)) values[n++] = pwm_value[i];
    }
    return n;
}

static rt_size_t pwm_write(actuator_dev_t dev, rt_uint16_t sel, const rt_uint16_t* values, rt_size_t size)
{
    (void)dev;
    rt_size_t n = 0;
    for (unsigned i = 0; i < PWM_CHANNELS && n < size; i++) {
        if (sel & (1U << i)) write_channel(i, values[n++]);
    }
    return n;
}

static const struct actuator_ops pwm_ops = {
    .act_config = pwm_config, .act_control = pwm_control,
    .act_read = pwm_read, .act_write = pwm_write
};
static struct actuator_device pwm_device = {
    .chan_mask = 0xFF,
    .range = { 1000, 2000 },
    .config = { .protocol = ACT_PROTOCOL_PWM, .chan_num = PWM_CHANNELS,
                .pwm_config = { .pwm_freq = 50 } },
    .ops = &pwm_ops
};

rt_err_t drv_pwm_init(void)
{
    pwm_gpio_init();
    pwm_timer_init();
    return hal_actuator_register(&pwm_device, "aux_out", RT_DEVICE_FLAG_RDWR, NULL);
}
