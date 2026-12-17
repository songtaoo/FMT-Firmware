/******************************************************************************
 * Copyright 2020 The Firmament Authors. All Rights Reserved.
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
#include "interface.h"
#include "debug.h"
#include "ppm_decoder.h"
#include "pwm.h"
#include "sbus.h"
#include "time.h"
#include "usart.h"
#include <stdlib.h>
#include <string.h>

static struct IOPacket rx_pkt, tx_pkt;
static uint8_t _recv_sync = 0;
#ifdef FMT_IO_DRONEER_X6
#define ACTUATOR_TIMEOUT_MS 500U
static uint32_t last_actuator_ms;
static uint8_t actuators_enabled;
#endif
IO_RCConfig rc_config = {
    .protocol = 1,
    .sample_time = 0.05
};
IO_ActuatorConfig motor_config = {
    .pwm_freq = 50
};

extern ppm_encoder_t ppm_param;

uint8_t rc_signal_ready(void)
{
    static uint32_t prev_time = 0;
    uint32_t time = time_nowMs();

    if (rc_config.sample_time <= 0) {
        // inherit sample time
        return 1;
    }

    if (time - prev_time >= (uint32_t)(rc_config.sample_time * 1e3 + 0.5)) {
        prev_time = time;
        return 1;
    }

    return 0;
}

FMT_Error send_io_cmd(uint8_t code, void* data, uint16_t len)
{
    FMT_Error ret = SYS_ERROR;

    if (set_io_pkt(&tx_pkt, code, data, len) == SYS_EOK) {
        uint32_t w_size = PKT_SIZE(&tx_pkt);
        if (send((uint8_t*)&tx_pkt, w_size) == w_size) {
            ret = SYS_EOK;
        }
    }

    return ret;
}

uint8_t sync_finish(void)
{
    return _recv_sync;
}

FMT_Error handle_rx_packet(struct IOPacket* pkt)
{
    FMT_Error ret = SYS_EOK;
    uint8_t crc = pkt->crc;

    pkt->crc = 0;
    if (crc != crc_packet(pkt)) {
        return SYS_EINVAL;
    }

    switch (pkt->code) {
    case IO_CODE_SYNC: {
        _recv_sync = 1;
    } break;

    case IO_CODE_REBOOT: {
        uint16_t* magic = (uint16_t*)pkt->data;
        if (*magic == IO_REBOOT_MAGIC) {
            /* reboot the system */
            NVIC_SystemReset();
        } else {
            ret = SYS_EINVAL;
        }
    } break;

    case IO_CODE_W_ACTUATOR: {
#ifdef FMT_IO_DRONEER_X6
        if (pkt->len < sizeof(uint16_t)) {
            return SYS_EINVAL;
        }
#endif
        uint16_t chan_mask = *(uint16_t*)pkt->data;
        uint16_t* value = (uint16_t*)&pkt->data[2];

#ifdef FMT_IO_DRONEER_X6
        if (chan_mask & ~0x00ffU) {
            return SYS_EINVAL;
        }
        uint8_t count = 0;
        for (uint8_t i = 0; i < 8; i++) {
            count += (chan_mask >> i) & 1U;
        }
        if (pkt->len != sizeof(uint16_t) * (count + 1U)) {
            return SYS_EINVAL;
        }
#endif

        handle_motor_pkt(chan_mask, value);
#ifdef FMT_IO_DRONEER_X6
        last_actuator_ms = time_nowMs();
#endif
    } break;

    case IO_CODE_CTRL_ACTUATOR: {
#ifdef FMT_IO_DRONEER_X6
        if (pkt->len < 1U) {
            return SYS_EINVAL;
        }
#endif
        int enable = pkt->data[0];

        pwm_configure(PWM_CMD_ENABLE, &enable);
#ifdef FMT_IO_DRONEER_X6
        if (enable && !actuators_enabled) {
            /* Allow the first PWM frame to arrive after the arm command. */
            last_actuator_ms = time_nowMs();
        }
        actuators_enabled = (enable != 0);
#endif
    } break;

    case IO_CODE_CONFIG_ACTUATOR: {
        IO_ActuatorConfig new_config = *((IO_ActuatorConfig*)pkt->data);

        if (new_config.pwm_freq >= 50 && new_config.pwm_freq <= 400) {
            motor_config = new_config;
            pwm_configure(PWM_CMD_SET_FREQ, &motor_config.pwm_freq);
        } else {
            ret = SYS_EINVAL;
        }
    } break;

    case IO_CODE_CONFIG_RC: {
        IO_RCConfig new_config = *((IO_RCConfig*)pkt->data);

        /* check if we need switch protocol */
        if (new_config.protocol && new_config.protocol != rc_config.protocol) {
            if (new_config.protocol == 1) {
                ppm_decoder_deinit();
                sbus_init();
            } else if (new_config.protocol == 2) {
                sbus_deinit();
                ppm_decoder_init();
            } else {
                debug("invalid rc protocol:%d\n", new_config.protocol);
                return SYS_EINVAL;
            }
        }
        rc_config = new_config;
    } break;

#if defined(FMT_IO_DRONEER_X6) && !defined(FMT_IO_STANDALONE)
    case 0x09: { /* Report CRC of the full PX4IOv2 application region. */
        if (pkt->len || actuators_enabled) return SYS_EINVAL;
        static uint32_t crc;
        static uint8_t ready;
        if (!ready) {
            const uint8_t *app = (const uint8_t *)0x08001000U;
            for (unsigned i = 0; i < 61440; ++i) {
                crc ^= app[i];
                for (unsigned j = 0; j < 8; ++j)
                    crc = (crc >> 1) ^ ((crc & 1U) ? 0xedb88320U : 0U);
            }
            ready = 1;
        }
        send_io_cmd(0x09, &crc, sizeof(crc));
    } break;
#endif
    case IO_CODE_DBG_TEXT: {
        char recv_str[IO_BUFFER_SIZE];

        strncpy(recv_str, pkt->data, pkt->len);
        recv_str[pkt->len] = '\0';

        if (strcmp("hello", recv_str) == 0) {
            /* say hello to FMU */
            debug("Hello, this is FMT IO!\n");
        }
    } break;

    default:
        ret = SYS_EINVAL;
        break;
    }

    return ret;
}

void interface_listen(void)
{
    uint8_t c;
    while (read_ch(&c)) {
        if (io_parse_char(&rx_pkt, c) == SYS_EOK) {
            handle_rx_packet(&rx_pkt);
        }
    }
}

#ifdef FMT_IO_DRONEER_X6
void interface_check_failsafe(void)
{
    if (actuators_enabled &&
        (uint32_t)(time_nowMs() - last_actuator_ms) > ACTUATOR_TIMEOUT_MS) {
        int disable = 0;
        pwm_configure(PWM_CMD_ENABLE, &disable);
        actuators_enabled = 0;
        _recv_sync = 0;
    }
}
#endif

FMT_Error interface_init(void)
{
    init_io_pkt(&rx_pkt);
    init_io_pkt(&tx_pkt);
}
