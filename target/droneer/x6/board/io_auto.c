/* Droneer X6 IO migration. Runs before any serial5 DMA or actuator task. */
#ifdef FMT_X6_AUTO_IO
#include <board.h>
#include <firmament.h>
#include <string.h>
#include "hal/serial/serial.h"
#include "module/fmtio/protocol.h"
#include "../build/io_image.h"

static const char *result = "not started";
static uint32_t rev, board_id, capacity, actual, written;
static serial_dev_t uart;
static bool ap;

void x6_io_report(void)
{
    console_printf("Droneer X6 AutoIO: %s BL=%u board=%u size=%u sent=%u CRC=%08x expected=%08x\n",
                   result, (unsigned)rev, (unsigned)board_id, (unsigned)capacity,
                   (unsigned)written, (unsigned)actual, IO_CRC);

}

/* Poll during startup only. All transaction deadlines are in ms. */
static bool speed(uint32_t baud)
{
    struct serial_configure cfg = uart->config;
    cfg.baud_rate = baud;
    if (uart->ops->configure(uart, &cfg) != RT_EOK) return false;
    /* Buffer a complete register response across interrupts. */
    USART6->CR1 &= ~USART_CR1_UE;
    USART6->CR1 |= USART_CR1_FIFOEN;
    USART6->CR1 |= USART_CR1_UE;
    return true;
}

static void drain(void)
{
    USART6->ICR = USART_ICR_ORECF | USART_ICR_FECF | USART_ICR_NECF;
    USART6->RQR = USART_RQR_RXFRQ;
}

static bool send_bytes(const uint8_t *p, unsigned n)
{
    uint32_t start = systime_now_ms();
    drain();
    while (n--) {
        while (!(USART6->ISR & USART_ISR_TXE_TXFNF))
            if (systime_now_ms() - start > 40) return false;
        USART6->TDR = *p++;
    }
    while (!(USART6->ISR & USART_ISR_TC)) {
        if (systime_now_ms() - start > 40) return false;
    }
    return true;
}

static bool receive(uint8_t *p, unsigned n, unsigned ms)
{
    uint32_t start = systime_now_ms();
    while (n) {
        if (USART6->ISR & USART_ISR_RXNE_RXFNE) {
            *p++ = USART6->RDR;
            --n;
        } else if (systime_now_ms() - start >= ms) {
            return false;
        } else if (ms >= 50) {
            systime_msleep(1);
        }
    }
    return true;
}

static uint8_t crc8(const uint8_t *p, unsigned n)
{
    uint8_t c = 0;
    while (n--) {
        c ^= *p++;
        for (int i = 0; i < 8; ++i)
            c = (c << 1) ^ ((c & 128) ? 7 : 0);
    }
    return c;
}

/* PX4IO register protocol v5: read one register, or request BL reboot. */
static bool px_reg(uint8_t page, uint8_t offset, uint16_t *v)
{
    uint8_t b[6] = {1, 0, page, offset, 0, 0};
    if (!v) {
        uint16_t key = 14662;
        b[0] = 0x41;
        memcpy(b + 4, &key, 2);
    }
    b[1] = crc8(b, sizeof(b));
    unsigned len = v ? 6 : 4;
    if (!send_bytes(b, sizeof(b)) || !receive(b, len, 12)) return false;
    uint8_t check = b[1];
    b[1] = 0;
    /* ArduPilot acknowledges writes with page and offset cleared. */
    if (!v && ap) page = offset = 0;
    if (b[0] != (v ? 1 : 0) || b[2] != page || b[3] != offset || crc8(b, len) != check)
        return false;
    if (v) memcpy(v, b + 4, 2);
    return true;
}

static bool fmt_request(uint8_t code, void *data, unsigned len)
{
    static struct IOPacket pkt;
    init_io_pkt(&pkt);
    return set_io_pkt(&pkt, code, data, len) == FMT_EOK &&
           send_bytes((uint8_t *)&pkt, PKT_SIZE(&pkt));
}

static bool fmt_crc(void)
{
    uint8_t b[10];
    if (!fmt_request(9, NULL, 0) || !receive(b, sizeof(b), 100)) return false;
    uint8_t check = b[5];
    b[5] = 0;
    if (memcmp(b, "\x5c\xfa\x09\x04\x00", 5) || crc8(b, 10) != check) return false;
    memcpy(&actual, b + 6, 4);
    return true;
}

static bool bl(const uint8_t *cmd, unsigned n, uint32_t *val, unsigned timeout)
{
    uint8_t r[6];
    unsigned k = val ? 4 : 0;
    if (!send_bytes(cmd, n) || !receive(r, k + 2, timeout) ||
        r[k] != 0x12 || r[k+1] != 0x10) return false;
    if (val) memcpy(val, r, 4);
    return true;
}

static bool info(uint8_t key, uint32_t *v)
{
    uint8_t cmd[] = {0x22, key, 0x20};
    return bl(cmd, sizeof(cmd), v, 50);
}

static bool sync_bl(void)
{
    const uint8_t sync[] = {0x21, 0x20};
    for (int i = 0; i < 30; ++i) {
        if (bl(sync, 2, NULL, 15) && bl(sync, 2, NULL, 15)) return true;
        systime_msleep(5);
    }
    return false;
}

static const char *program(void)
{
    if (!info(1, &rev) || !info(2, &board_id) || !info(4, &capacity))
        return "BL identity incomplete, skipped";
    if (rev < 3 || rev > 5 || board_id != 10 || capacity != 61440)
        return "incompatible BL, skipped";
    uint32_t sp, pc, sum = 0;
    memcpy(&sp, image, 4);
    memcpy(&pc, image + 4, 4);
    if (sp <= 0x20000000 || sp > 0x20002000 || !(pc & 1) ||
        pc < 0x08001001 || pc >= 0x08001000 + sizeof(image) ||
        sizeof(image) > capacity || sizeof(image)%4) return "bad image layout";
    for (unsigned i = 0; i < capacity; ++i) {
        sum ^= i < sizeof(image) ? image[i] : 255;
        for (int j = 0; j < 8; ++j) sum = (sum >> 1) ^ ((sum & 1) ? 0xedb88320U : 0);
    }
    if (sum != IO_CRC) return "bad embedded CRC";
    const uint8_t erase[] = {0x23, 0x20}, verify[] = {0x29, 0x20}, boot[] = {0x30, 0x20};
    if (!bl(verify, 2, &actual, 2000)) return "preflight CRC unavailable";
    if (actual == IO_CRC) {
        if (!send_bytes(boot, 2)) return "restart failed";
        systime_msleep(250);
        if (speed(921600)) {
            for (int i=0; i<6; ++i)
                if (fmt_crc() && actual == IO_CRC) return "already current";
        }
        return "CRC matched, application unconfirmed";
    }
    if (!sync_bl() || !info(2, &board_id) || board_id != 10 ||
        !info(4, &capacity) || capacity != 61440) return "BL recheck failed";
    if (!bl(erase, 2, NULL, 5000)) return "erase not acknowledged";
    while (written < sizeof(image)) {
        uint8_t pkt[67] = {0x27};
        unsigned n = sizeof(image) - written;
        if (n > 64) n = 64;
        pkt[1] = n;
        memcpy(pkt + 2, image + written, n);
        pkt[n+2] = 0x20;
        if (!bl(pkt, n+3, NULL, 500)) return "write failed";
        written += n;
    }
    if (!bl(verify, 2, &actual, 2000) || actual != IO_CRC) return "BL CRC failed";
    if (!send_bytes(boot, 2)) return "reboot failed";
    systime_msleep(250);
    if (speed(921600)) {
        for (int i = 0; i < 6; ++i)
            if (fmt_crc() && actual == IO_CRC) return "updated and verified";
    }
    return "BL CRC passed, application unconfirmed";
}

static const char *migrate(void)
{
    if (!speed(115200)) return "BL UART failed";
    systime_msleep(10);
    if (sync_bl()) return program();
    if (!speed(921600)) return "FMT UART failed";
    for (int i = 0; i < 3; ++i) {
        if (fmt_crc()) {
            if (actual == IO_CRC) return "already current";
            uint16_t magic = IO_REBOOT_MAGIC;
            if (!fmt_request(IO_CODE_REBOOT, &magic, 2)) return "FMT restart failed";
            return speed(115200) && sync_bl() ? program() : "FMT BL not found";
        }
    }
    if (!speed(1500000)) return "PX4 UART failed";
    for (int i = 0; i < 8; ++i) {
        uint16_t v, h, status;
        systime_msleep(15);
        if (!px_reg(0, 0, &v)) continue;
        if (!px_reg(0, 1, &h)) continue;
        ap = v == 4 && h == 10;
        if (!ap && !(v == 5 && h == 2)) continue;
        /* AP page_reg_status.flag_safety_off at byte 32. */
        if (!px_reg(1, ap ? 16 : 2, &status)) continue;
        if (status & (ap ? 255 : 1)) return "IO outputs not safe, skipped";
        if (!px_reg(50, 10, NULL)) return "IO reboot not acknowledged";
        systime_msleep(85);
        return speed(115200) && sync_bl() ? program() : "IO BL not found";
    }
    /* No identified application or compatible waiting bootloader. */
    return "unknown IO application, skipped";
}

void x6_io_startup(void)
{
    uart = (serial_dev_t)rt_device_find("serial5");
    if (!uart || uart->parent.ref_count) {
        result = "UART unavailable";
        return;
    }
    result = migrate();
    if (uart->ops->configure(uart, &uart->config) != RT_EOK) result = "UART restore failed";
    drain();
}
#endif
