/* Address-only ACK check before the I2C4 controller takes ownership.
 * No register data, writes or general call. Both wires remain open drain. */
#include <firmament.h>
#include "board.h"

int x6_ack[6];
unsigned x6_pull;
#define SCL GPIO_PIN_14
#define SDA GPIO_PIN_15

static void line(uint16_t pin, int high)
{
    HAL_GPIO_WritePin(GPIOF, pin, high ? GPIO_PIN_SET : GPIO_PIN_RESET);
    for (volatile unsigned i = 0; i < 800; ++i) { __NOP(); }
}

static int probe(uint8_t addr)
{
    line(SDA | SCL, 1);
    if ((GPIOF->IDR & (SDA | SCL)) != (SDA | SCL)) return -1;
    line(SDA, 0);
    for (int bit = 7; bit >= 0; --bit) {
        line(SCL, 0);
        line(SDA, (addr << 1) & (1U << bit));
        line(SCL, 1);
    }
    line(SCL, 0);
    line(SDA, 1);
    line(SCL, 1);
    int ack = !(GPIOF->IDR & SDA);
    line(SCL, 0);
    line(SDA, 0);
    line(SCL, 1);
    line(SDA, 1);
    return ack;
}

void x6_bus_check(void)
{
    const uint8_t addr[] = {0x20, 0x50, 0x63, 0x64, 0x76, 0x77};
    __HAL_RCC_GPIOB_CLK_ENABLE();
    GPIO_InitTypeDef pins = { .Pin = GPIO_PIN_14 | GPIO_PIN_15,
        .Mode = GPIO_MODE_INPUT, .Pull = GPIO_PULLUP };
    HAL_GPIO_Init(GPIOB, &pins);
    HAL_GPIO_WritePin(GPIOF, SDA | SCL, GPIO_PIN_SET);
    pins.Mode = GPIO_MODE_OUTPUT_OD;
    pins.Pin = SDA | SCL;
    HAL_GPIO_Init(GPIOF, &pins);
    for (unsigned i = 0; i < sizeof(addr); ++i) x6_ack[i] = probe(addr[i]);
    x6_pull = (GPIOB->IDR >> 14) & 3U;
    HAL_GPIO_DeInit(GPIOB, GPIO_PIN_14 | GPIO_PIN_15);
}
