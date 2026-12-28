/*
 * canTest.c - Audi TT 8N DIS ("FIS") Priority Orchestrator POC (v30)
 *
 * Demonstrates clean grab, release, and priority preemption between Radio
 * (Area A top banner) and Fullscreen Navigation (500 m + Arrow + AUDI TT):
 *
 *   - Boot  (State 0): Idle / All displays off.
 *   - Push 1 (State 1): SHOW RADIO       -> Displays "AUDI TT  / RADIO ON" on upper FIS.
 *   - Push 2 (State 2): CLEAR RADIO      -> Clears upper FIS radio text immediately.
 *   - Push 3 (State 3): SHOW NAVIGATION  -> Displays "500 m" + Arrow + "AUDI TT" & holds
 *                                           rock-solid using 200ms keep-alive pings.
 *   - Push 4 (State 4): CLEAR NAVIGATION -> Releases Navigation (0xA8 + 0x604=00) back
 *                                           to ColorMFA gauges immediately.
 */

#include <avr/io.h>
#include <avr/interrupt.h>
#include <util/delay.h>
#include <stdio.h>
#include <string.h>
#include <avr/pgmspace.h>
#include "USART0.h"
#include "SJA1000.h"
#include "TJA1054.h"

#define RBS                 0x01
#define DOS                 0x02
#define CDO                 0x08

#define MAX_FRAME_PAYLOAD   35
#define BODY_GAP_MS         5
#define ACK_TIMEOUT_MS      150
#define MSG_TIMEOUT_MS      400
#define STEP_GAP_MS         10

/* Push Buttons PB3 (by LD4) & PB2 (by LD3) on J3=IN */
#define BTN_MASK_B          ((1 << PB3) | (1 << PB2))

typedef enum {
    POC_IDLE_BOOT = 0,
    POC_RADIO_ON  = 1,
    POC_RADIO_OFF = 2,
    POC_NAVI_ON   = 3,
    POC_NAVI_OFF  = 4
} poc_state_t;

static uint32_t    g_ms         = 0;
static uint8_t     g_sn         = 0;
static uint8_t     g_ack        = 0xFF;
static uint8_t     g_rnr        = 0;
static uint8_t     g_got_a1     = 0;
static uint8_t     g_cluster_a0 = 0;
static poc_state_t g_state      = POC_IDLE_BOOT;
static uint8_t     g_btn_event  = 0;

static uint8_t     g_last_pinb  = BTN_MASK_B;
static uint8_t     g_hold_count = 0;
static uint8_t     g_cooldown   = 0;

static uint8_t     g_rx_buf[32];
static uint8_t     g_rx_len     = 0;
static uint8_t     g_rx_ready   = 0;
static uint8_t     g_rx_msg[32];
static uint8_t     g_rx_msg_len = 0;

static int uart_putchar(char c, FILE *stream)
{
    (void)stream;
    if (c == '\n') USART0_Transmit('\r');
    USART0_Transmit((uint8_t)c);
    return 0;
}
static FILE mystdout = FDEV_SETUP_STREAM(uart_putchar, NULL, _FDEV_SETUP_WRITE);

static void buttons_init(void)
{
    DDRB  &= ~BTN_MASK_B;
    PORTB |=  BTN_MASK_B;
    _delay_ms(5);
    g_last_pinb = PINB & BTN_MASK_B;
}

static void poll_triggers(void)
{
    if (DataInReceiveBuffer()) {
        uint8_t ch = USART0_Receive();
        printf_P(PSTR("\n%8lu [Trigger] Serial key 0x%02X\n"), g_ms, ch);
        g_btn_event = 1;
    }

    if (g_cooldown > 0) {
        g_cooldown--;
        g_last_pinb  = PINB & BTN_MASK_B;
        g_hold_count = 0;
        return;
    }

    uint8_t cur_b = PINB & BTN_MASK_B;

    if (!(cur_b & (1 << PB3)) && (g_last_pinb & (1 << PB3))) {
        g_hold_count++;
        if (g_hold_count >= 15) {
            g_last_pinb  = cur_b;
            g_hold_count = 0;
            g_cooldown   = 250;
            g_btn_event  = 1;
            printf_P(PSTR("\n%8lu [Button] PB3 Pressed!\n"), g_ms);
        }
    } else if (!(cur_b & (1 << PB2)) && (g_last_pinb & (1 << PB2))) {
        g_hold_count++;
        if (g_hold_count >= 15) {
            g_last_pinb  = cur_b;
            g_hold_count = 0;
            g_cooldown   = 250;
            g_btn_event  = 1;
            printf_P(PSTR("\n%8lu [Button] PB2 Pressed!\n"), g_ms);
        }
    } else {
        g_hold_count = 0;
        g_last_pinb  = cur_b;
    }
}

static void tx_6c0(uint8_t len, uint8_t d0, uint8_t d1, uint8_t d2, uint8_t d3,
                   uint8_t d4, uint8_t d5, uint8_t d6, uint8_t d7)
{
    CAN_Transmit(0x6C0, len, d0, d1, d2, d3, d4, d5, d6, d7);
}

/* ================================================================ */
/* State 1 & 2: Radio Top Banner Grab & Release                     */
/* ================================================================ */
static void radio_send_banner(void)
{
    CAN_Transmit(0x439, 6, 0x19, 0x02, 0x40, 0x02, 0x00, 0x00, 0, 0);
    _delay_ms(2);
    CAN_Transmit(0x660, 8, 0x01, 0x01, 0x4A, 0x19, 0x2E, 0x27, 0x00, 0x00);
    _delay_ms(2);
    CAN_Transmit(0x661, 8, 0x83, 0x01, 0x12, 0xA0, 0x00, 0x00, 0x00, 0x00);
    _delay_ms(2);
    CAN_Transmit(0x663, 8, 0x01, 0x01, 0x12, 0xA0, 0x00, 0x00, 0x12, 0x00);
    _delay_ms(2);
    CAN_Transmit(0x664, 8, 0x01, 0x02, 0x12, 0x00, 0x00, 0x00, 0x00, 0x00);
    _delay_ms(2);
    CAN_Transmit(0x263, 8, 'A', 'U', 'D', 'I', ' ', 'T', 'T', ' ');
    _delay_ms(2);
    CAN_Transmit(0x261, 8, 'R', 'A', 'D', 'I', 'O', ' ', 'O', 'N');
}

static void radio_clear_banner(void)
{
    for (uint8_t i = 0; i < 3; i++) {
        CAN_Transmit(0x263, 8, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00);
        _delay_ms(2);
        CAN_Transmit(0x261, 8, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00);
        _delay_ms(2);
        CAN_Transmit(0x661, 8, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00);
        _delay_ms(2);
        CAN_Transmit(0x660, 8, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00);
        _delay_ms(10);
    }
}

/* ================================================================ */
/* State 3 & 4: Navigation Center Screen Grab & Release             */
/* ================================================================ */
static void send_rns_wakeup_once(void)
{
    CAN_Transmit(0x436, 6, 0x36, 0x02, 0xC0, 0x01, 0x00, 0x00, 0, 0);
    _delay_ms(2);
    CAN_Transmit(0x43B, 6, 0x08, 0x02, 0xC0, 0x01, 0x00, 0x00, 0, 0);
    _delay_ms(2);
    CAN_Transmit(0x604, 8, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00);
}

static void send_nav_on_status(void)
{
    CAN_Transmit(0x604, 8, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00);
}

static void handle_6c1(const uint8_t *d, uint8_t len)
{
    if (len < 1) return;
    uint8_t b0 = d[0];
    uint8_t hi = b0 & 0xF0;

    if (b0 == 0xA0) {
        tx_6c0(2, 0xA1, 0x0F, 0, 0, 0, 0, 0, 0);
        g_sn = 0;
        g_cluster_a0 = 1;
    } else if (b0 == 0xA1) {
        g_got_a1 = 1;
    } else if (b0 == 0xA3) {
        tx_6c0(2, 0xA1, 0x0F, 0, 0, 0, 0, 0, 0);
    } else if (hi == 0xB0) {
        g_ack = b0 & 0x0F;
    } else if (hi == 0x90) {
        g_rnr = 1;
    } else if (hi == 0x00 || hi == 0x10 || hi == 0x20 || hi == 0x30) {
        for (uint8_t i = 1; i < len && g_rx_len < sizeof(g_rx_buf); i++) {
            g_rx_buf[g_rx_len++] = d[i];
        }
        if (hi == 0x00 || hi == 0x10) {
            tx_6c0(1, 0xB0 | ((b0 + 1) & 0x0F), 0, 0, 0, 0, 0, 0, 0);
        }
        if (hi == 0x10 || hi == 0x30) {
            for (uint8_t i = 0; i < g_rx_len; i++) g_rx_msg[i] = g_rx_buf[i];
            g_rx_msg_len = g_rx_len;
            g_rx_ready   = 1;
            g_rx_len     = 0;
        }
    }
}

static void rx_poll(void)
{
    uint8_t guard = 32;
    while ((CAN_STATUS & RBS) && guard--) {
        uint16_t id = ((uint16_t)CAN_RX_BUF1 << 3) | (CAN_RX_BUF2 >> 5);
        uint8_t  n  = CAN_RX_FRMINFO & 0x0F;
        if (n > 8) n = 8;
        uint8_t b[8];
        for (uint8_t i = 0; i < n; i++) {
            b[i] = *(volatile uint8_t *)(CAN_RX_DATA_BASE + i);
        }
        CAN_CMD = (CAN_STATUS & DOS) ? (RRB | CDO) : RRB;
        if (id == 0x6C1) {
            handle_6c1(b, n);
        }
    }
}

static void service_1ms(void)
{
    rx_poll();
    poll_triggers();
    _delay_ms(1);
    g_ms++;
}

static void service_ms(uint16_t ms)
{
    while (ms--) {
        service_1ms();
        if (g_btn_event) break;
    }
}

static uint8_t send_frame(const uint8_t *p, uint8_t len)
{
    uint8_t off = 0;
    if (len == 0 || len > MAX_FRAME_PAYLOAD) return 0;
    g_rx_ready = 0;

    while (1) {
        uint8_t rem  = len - off;
        uint8_t n    = (rem > 7) ? 7 : rem;
        uint8_t last = (rem <= 7);
        uint8_t f[7] = { 0, 0, 0, 0, 0, 0, 0 };
        for (uint8_t i = 0; i < n; i++) f[i] = p[off + i];
        g_ack = 0xFF;
        g_rnr = 0;
        tx_6c0(n + 1, (last ? 0x10 : 0x20) | (g_sn & 0x0F), f[0], f[1], f[2], f[3], f[4], f[5], f[6]);
        g_sn = (g_sn + 1) & 0x0F;
        off += n;
        if (last) break;
        service_ms(BODY_GAP_MS);
    }

    for (uint16_t t = 0; t < ACK_TIMEOUT_MS; t++) {
        service_1ms();
        if (g_btn_event) return 0;
        if (g_rnr) { g_rnr = 0; t = 0; }
        if (g_ack != 0xFF) {
            if (g_ack != g_sn) { g_sn = g_ack; return 0; }
            service_ms(2);
            return 1;
        }
    }
    return 0;
}

static uint8_t wait_msg(uint8_t b0, uint8_t b1, uint16_t timeout_ms)
{
    while (timeout_ms--) {
        service_1ms();
        if (g_btn_event) return 0;
        if (g_rx_ready) {
            g_rx_ready = 0;
            if (g_rx_msg_len >= 1 && g_rx_msg[0] == b0 &&
                (b1 == 0xFF || (g_rx_msg_len >= 2 && g_rx_msg[1] == b1))) {
                return 1;
            }
        }
    }
    return 0;
}

static uint8_t step(const uint8_t *msg, uint8_t len, uint8_t want0, uint8_t want1)
{
    if (!send_frame(msg, len)) return 0;
    if (want0 != 0xFF) {
        if (!wait_msg(want0, want1, MSG_TIMEOUT_MS)) return 0;
    }
    service_ms(STEP_GAP_MS);
    return 1;
}

static uint8_t commit(void)
{
    static const uint8_t m_commit[] = { 0x39 };
    return send_frame(m_commit, sizeof(m_commit));
}

static uint8_t keepalive_a3(void)
{
    g_got_a1 = 0;
    tx_6c0(1, 0xA3, 0, 0, 0, 0, 0, 0, 0);
    for (uint8_t t = 0; t < 35; t++) {
        service_1ms();
        if (g_btn_event || g_got_a1) return 1;
    }
    return 0;
}

/* Exact v26/v28 payloads verified in IMG_2847.jpg */
static const uint8_t g_rnse_b1[] = {
    0x57, 0x05, 0x26, 0x00, 0x05, 'N', 'W',
    0x57, 0x08, 0x26, 0x00, 0x1E, '5', '0', '0', 0x65, 0x0D,
    0x57, 0x0A, 0x26, 0x00, 0x3A, 'A', 'U', 'D', 'I', 0x65, 'T', 'T'
};

static const uint8_t g_rnse_b2[] = {
    0x57, 0x04, 0x0B, 0x16, 0x27, 0x11,
    0x57, 0x04, 0x0B, 0x22, 0x27, 0x13,
    0x57, 0x04, 0x0B, 0x1C, 0x27, 0x3A,
    0x57, 0x04, 0x0B, 0x1C, 0x2E, 0x3A
};

static uint8_t draw_rnse_maneuver(void)
{
    if (!send_frame(g_rnse_b1, sizeof(g_rnse_b1))) return 0;
    keepalive_a3();
    service_ms(5);

    if (!send_frame(g_rnse_b2, sizeof(g_rnse_b2))) return 0;
    keepalive_a3();
    service_ms(5);

    return commit();
}

static uint8_t run_rnse_session(void)
{
    static const uint8_t m15[]     = { 0x15, 0x02, 0x01, 0x02, 0x00, 0x00 };
    static const uint8_t m01_200[] = { 0x01, 0x02, 0x00 };
    static const uint8_t m01_201[] = { 0x01, 0x02, 0x01 };
    static const uint8_t m01_100[] = { 0x01, 0x01, 0x00 };
    static const uint8_t m08[]     = { 0x08 };
    static const uint8_t m09[]     = { 0x09, 0x20, 0x00, 0x50, 0x07, 0x12,
                                       'N', 'A', 'V', 'L', 'L', '-', '0', '2', '0', '0', 0x00 };
    static const uint8_t m24[]     = { 0x24 };
    static const uint8_t m28[]     = { 0x28 };
    static const uint8_t m20[]     = { 0x20, 0x3B, 0xA0, 0x00 };
    static const uint8_t m_claim[] = { 0x52, 0x05, 0x82, 0x00, 0x00, 0x40, 0x58 };

    send_rns_wakeup_once();
    service_ms(20);

    uint8_t connected = 0;
    for (uint8_t attempt = 0; attempt < 10; attempt++) {
        if (g_btn_event) return 0;
        g_got_a1     = 0;
        g_cluster_a0 = 0;
        tx_6c0(3, 0xA0, 0x0F, 0x00, 0, 0, 0, 0, 0);
        for (uint8_t t = 0; t < 60; t++) {
            service_1ms();
            if (g_btn_event) return 0;
            if (g_got_a1 || g_cluster_a0) {
                connected = 1;
                break;
            }
        }
        if (connected) break;
    }
    if (!connected) return 0;

    g_sn       = 0;
    g_rx_len   = 0;
    g_rx_ready = 0;
    service_ms(STEP_GAP_MS);

    if (!step(m15, sizeof(m15), 0x00, 0x01)) return 0;
    if (!step(m01_200, sizeof(m01_200), 0x00, 0x01)) return 0;
    for (uint8_t i = 0; i < 4; i++) { keepalive_a3(); service_ms(STEP_GAP_MS); }
    if (!step(m01_201, sizeof(m01_201), 0x00, 0x01)) return 0;
    if (!step(m01_100, sizeof(m01_100), 0xFF, 0xFF)) return 0;
    if (!step(m08, sizeof(m08), 0x09, 0xFF)) return 0;
    if (!step(m09, sizeof(m09), 0xFF, 0xFF)) return 0;
    if (!step(m24, sizeof(m24), 0x25, 0x00)) return 0;
    for (uint8_t i = 0; i < 4; i++) { keepalive_a3(); service_ms(STEP_GAP_MS); }
    if (!step(m28, sizeof(m28), 0x29, 0xFF)) return 0;
    if (!step(m20, sizeof(m20), 0x21, 0x3B)) return 0;

    if (!send_frame(m_claim, sizeof(m_claim))) return 0;
    if (!wait_msg(0x53, 0x8A, 300)) return 0;

    if (!commit()) return 0;
    keepalive_a3();
    service_ms(5);

    if (!draw_rnse_maneuver()) return 0;

    printf_P(PSTR("%8lu [Navi] 500m + Arrow + AUDI TT Committed & Locked!\n"), g_ms);
    return 1;
}

static void nav_clear_and_release(void)
{
    tx_6c0(1, 0xA8, 0, 0, 0, 0, 0, 0, 0);
    _delay_ms(5);

    for (uint8_t i = 0; i < 3; i++) {
        CAN_Transmit(0x604, 8, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00);
        _delay_ms(2);
        CAN_Transmit(0x43B, 6, 0x08, 0x12, 0x00, 0x00, 0x00, 0x00, 0, 0);
        _delay_ms(2);
        CAN_Transmit(0x436, 6, 0x36, 0x12, 0x00, 0x00, 0x00, 0x00, 0, 0);
        _delay_ms(10);
    }
}

static void advance_state(void)
{
    g_btn_event = 0;

    if (g_state == POC_IDLE_BOOT || g_state == POC_NAVI_OFF) {
        g_state = POC_RADIO_ON;
        printf_P(PSTR(">>> STATE 1: RADIO ON ('AUDI TT  / RADIO ON' on Upper FIS)\n"));
        radio_send_banner();
    } else if (g_state == POC_RADIO_ON) {
        g_state = POC_RADIO_OFF;
        printf_P(PSTR(">>> STATE 2: RADIO CLEARED (Upper FIS Released)\n"));
        radio_clear_banner();
    } else if (g_state == POC_RADIO_OFF) {
        g_state = POC_NAVI_ON;
        printf_P(PSTR(">>> STATE 3: NAVIGATION ON ('500 m' + Arrow + 'AUDI TT')\n"));
    } else if (g_state == POC_NAVI_ON) {
        g_state = POC_NAVI_OFF;
        printf_P(PSTR(">>> STATE 4: NAVIGATION CLEARED (0xA8 Disconnect + 0x604=00)\n"));
        nav_clear_and_release();
    }
}

int main(void)
{
    USART0_Init(BAUD115200);
    CAN_Reg_Init();
    TJA1054_Init();
    buttons_init();

    GICR  &= ~(1 << INT0);
    TIMSK  = 0x00;
    stdout = &mystdout;
    sei();

    SJA1000_Init(0x03, 0x4D, READWRITE);
    CAN_INTEN = 0x00;

    printf_P(PSTR("\n==================================================\n"));
    printf_P(PSTR(" CANDIP TT 8N 4-State Button Orchestrator (v30)\n"));
    printf_P(PSTR("==================================================\n"));
    printf_P(PSTR(" Active Buttons on J3: PB3 (by LD4) & PB2 (by LD3)\n"));
    printf_P(PSTR(" Press PB2 (or PB3 / SPACE) to cycle states:\n"));
    printf_P(PSTR("   1st Push -> STATE 1: Show Radio\n"));
    printf_P(PSTR("   2nd Push -> STATE 2: Clear Radio\n"));
    printf_P(PSTR("   3rd Push -> STATE 3: Show Navigation\n"));
    printf_P(PSTR("   4th Push -> STATE 4: Clear Navigation\n\n"));

    uint32_t last_radio = 0;

    while (1) {
        service_1ms();

        if (g_btn_event) {
            advance_state();
            last_radio = g_ms;
        }

        if (g_state == POC_RADIO_ON) {
            if ((g_ms - last_radio) >= 800) {
                last_radio = g_ms;
                radio_send_banner();
            }
        } else if (g_state == POC_NAVI_ON) {
            if (run_rnse_session()) {
                /*
                 * Clean Hold Loop:
                 * Once committed, keep ColorMFA's watchdog fed with 0x604 (01)
                 * and 0x6C0 (A0 0F 00) every 200 ms without touching the framebuffer!
                 */
                uint32_t last_ping = g_ms;
                while (!g_btn_event) {
                    service_1ms();
                    if ((g_ms - last_ping) >= 200) {
                        last_ping = g_ms;
                        send_nav_on_status();
                        tx_6c0(3, 0xA0, 0x0F, 0x00, 0, 0, 0, 0, 0);
                    }
                }
            } else {
                service_ms(100);
            }
        }
    }

    return 0;
}
