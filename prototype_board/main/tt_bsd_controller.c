/*
 * Audi TT 8N (Rev 2.2 PCB) — Unified Bench & Vehicle Verification Firmware
 * Target:  ESP32-WROOM-32E (ESP-IDF v5.4.1)
 *
 * Subsystems Verified:
 *   - Dual DRV2605L LRA Haptic Drivers (I2C0: SDA=21/SCL=22, I2C1: SDA=18/SCL=19)
 *   - 7-Channel Active-LOW Optocouplers (12V: D25, D26, D33 | 5V: D27, D32, D5, D4)
 *   - 12V Ignition Sense (ACC_SENSE on GPIO 34)
 *   - 100 kbps Fault-Tolerant CAN via TJA1055T/3 (TX=GPIO 14, RX=GPIO 13)
 *   - Concert II Top-Line Radio Banner + TP 1.6 / DDP Fullscreen FIS Takeover
 *   - UART2 External Serial Bridge (115200 8-N-1, TX=GPIO 17 / J1-17, RX=GPIO 16 / J1-18)
 */

#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "driver/twai.h"
#include "driver/uart.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_rom_sys.h"

static const char *TAG = "TT_GATEWAY";

/* ============================================================================
 * Pin Definitions (Rev 2.2 PCB)
 * ============================================================================ */
/* Dual DRV2605L I2C Buses */
#define I2C_LEFT_PORT       I2C_NUM_0
#define I2C_LEFT_SDA        GPIO_NUM_21
#define I2C_LEFT_SCL        GPIO_NUM_22

#define I2C_RIGHT_PORT      I2C_NUM_1
#define I2C_RIGHT_SDA       GPIO_NUM_18
#define I2C_RIGHT_SCL       GPIO_NUM_19

#define DRV2605_ADDR        0x5A
#define I2C_FREQ_HZ         100000

/* 7-Channel Optocouplers (Active-LOW, internal pull-up) */
#define PIN_OPTO_L_TURN     GPIO_NUM_25
#define PIN_OPTO_R_TURN     GPIO_NUM_26
#define PIN_OPTO_REVERSE    GPIO_NUM_33
#define PIN_OPTO_L_RED      GPIO_NUM_27
#define PIN_OPTO_R_RED      GPIO_NUM_32
#define PIN_OPTO_L_YEL      GPIO_NUM_5
#define PIN_OPTO_R_YEL      GPIO_NUM_4

/* 12V Ignition Sense (Input-only, external divider) */
#define PIN_ACC_SENSE       GPIO_NUM_34

/* TWAI CAN (TJA1055T/3 @ 100 kbps) */
#define PIN_CAN_TX          GPIO_NUM_14
#define PIN_CAN_RX          GPIO_NUM_13

/* UART0 (USB-C Console) & UART2 (TEYES / J1 Pins 17 & 18) */
#define UART_CONSOLE_PORT   UART_NUM_0
#define UART2_PORT          UART_NUM_2
#define PIN_UART2_TX        GPIO_NUM_17   /* J1 Pin 17: UART2_TX_CONN */
#define PIN_UART2_RX        GPIO_NUM_16   /* J1 Pin 18: UART2_RX_CONN */
#define UART2_BAUD          115200

/* ============================================================================
 * DRV2605L Registers
 * ============================================================================ */
#define DRV_REG_STATUS      0x00
#define DRV_REG_MODE        0x01
#define DRV_REG_LIB         0x03
#define DRV_REG_WAVESEQ1    0x04
#define DRV_REG_WAVESEQ2    0x05
#define DRV_REG_GO          0x0C
#define DRV_REG_RATEDV      0x16
#define DRV_REG_CLAMPV      0x17
#define DRV_REG_AUTOCALCOMP 0x18
#define DRV_REG_AUTOCALBEMF 0x19
#define DRV_REG_FEEDBACK    0x1A
#define DRV_REG_CTRL1       0x1B
#define DRV_REG_CTRL2       0x1C
#define DRV_REG_CTRL3       0x1D
#define DRV_REG_LRA_PERIOD  0x22

/* ============================================================================
 * TP 1.6 / DDP FIS Protocol Constants
 * ============================================================================ */
#define CAN_ID_DDP_TX       0x6C0
#define CAN_ID_DDP_RX       0x6C1
#define MAX_FRAME_PAYLOAD   48
#define BODY_GAP_MS         5
#define STEP_GAP_MS         15
#define ACK_TIMEOUT_MS      150
#define MSG_TIMEOUT_MS      250

/* ============================================================================
 * Global State
 * ============================================================================ */
static i2c_master_bus_handle_t g_i2c_left_bus   = NULL;
static i2c_master_dev_handle_t g_drv_left       = NULL;
static i2c_master_bus_handle_t g_i2c_right_bus  = NULL;
static i2c_master_dev_handle_t g_drv_right      = NULL;
static bool g_left_online  = false;
static bool g_right_online = false;

static bool g_twai_installed    = false;
static bool g_twai_bench_mode   = true;   /* true = NO_ACK loopback, false = NORMAL */
static bool g_tx_radio_enabled  = false;
static bool g_rx_sniffer_en     = false;
static bool g_fis_active        = false;
static bool g_ign_seen          = false;
static bool g_sleep_req         = false;

static bool g_wheel_cycle_en    = false;
static int  g_wheel_cycle_step  = 0;
static int64_t g_wheel_last_us  = 0;

static int64_t g_radio_last_us  = 0;

/* TP 1.6 Receive / Handshake State */
static uint8_t  g_sn            = 0;
static uint8_t  g_ack           = 0xFF;
static uint8_t  g_rnr           = 0;
static uint8_t  g_got_a1        = 0;
static uint8_t  g_got_a0        = 0;
static uint8_t  g_rx_ready      = 0;
static uint8_t  g_rx_msg[64];
static uint8_t  g_rx_msg_len    = 0;
static uint8_t  g_rx_accum[64];
static uint8_t  g_rx_accum_len  = 0;

typedef struct {
    gpio_num_t  pin;
    const char *name;
    int         stable_level;
    int         last_raw;
    int64_t     last_change_us;
} opto_ch_t;

static opto_ch_t g_optos[] = {
    { PIN_OPTO_L_TURN,  "Left Turn     (D25)", 1, 1, 0 },
    { PIN_OPTO_R_TURN,  "Right Turn    (D26)", 1, 1, 0 },
    { PIN_OPTO_REVERSE, "Reverse Gear  (D33)", 1, 1, 0 },
    { PIN_OPTO_L_RED,   "Left Red BSD  (D27)", 1, 1, 0 },
    { PIN_OPTO_R_RED,   "Right Red BSD (D32)", 1, 1, 0 },
    { PIN_OPTO_L_YEL,   "Left Yellow   (D5) ", 1, 1, 0 },
    { PIN_OPTO_R_YEL,   "Right Yellow  (D4) ", 1, 1, 0 },
};
#define NUM_OPTOS (sizeof(g_optos) / sizeof(g_optos[0]))

static int     g_acc_stable = -1;
static int     g_acc_last   = -1;
static int64_t g_acc_chg_us = 0;

/* ============================================================================
 * DRV2605L Helpers (ESP-IDF v5.4.1 i2c_master)
 * ============================================================================ */
static esp_err_t drv_write_reg(i2c_master_dev_handle_t dev, uint8_t reg, uint8_t val)
{
    uint8_t buf[2] = { reg, val };
    return i2c_master_transmit(dev, buf, sizeof(buf), 50);
}

static esp_err_t drv_read_reg(i2c_master_dev_handle_t dev, uint8_t reg, uint8_t *val)
{
    return i2c_master_transmit_receive(dev, &reg, 1, val, 1, 50);
}

static bool drv_init_channel(i2c_port_num_t port, gpio_num_t sda, gpio_num_t scl,
                             const char *side_name,
                             i2c_master_bus_handle_t *bus_out,
                             i2c_master_dev_handle_t *dev_out)
{
    i2c_master_bus_config_t bus_cfg = {
        .i2c_port = port,
        .sda_io_num = sda,
        .scl_io_num = scl,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    if (i2c_new_master_bus(&bus_cfg, bus_out) != ESP_OK) {
        ESP_LOGE(TAG, "%s I2C bus init failed", side_name);
        return false;
    }

    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address  = DRV2605_ADDR,
        .scl_speed_hz    = I2C_FREQ_HZ,
    };
    if (i2c_master_bus_add_device(*bus_out, &dev_cfg, dev_out) != ESP_OK) {
        ESP_LOGE(TAG, "%s DRV2605L add_device failed", side_name);
        return false;
    }

    uint8_t status = 0;
    if (drv_read_reg(*dev_out, DRV_REG_STATUS, &status) != ESP_OK) {
        ESP_LOGW(TAG, "%s DRV2605L NOT RESPONDING (SDA=%d SCL=%d)", side_name, sda, scl);
        return false;
    }

    /* Exit standby & configure for 170 Hz LRA auto-calibration */
    drv_write_reg(*dev_out, DRV_REG_MODE, 0x07);     /* Auto-calibration mode */
    drv_write_reg(*dev_out, DRV_REG_FEEDBACK, 0xB6); /* LRA mode, FB brake 3x, loop gain high */
    drv_write_reg(*dev_out, DRV_REG_RATEDV, 0x53);   /* ~2.0 Vrms rated voltage */
    drv_write_reg(*dev_out, DRV_REG_CLAMPV, 0x89);   /* ~3.0 Vpeak overdrive clamp */
    drv_write_reg(*dev_out, DRV_REG_CTRL1, 0x93);
    drv_write_reg(*dev_out, DRV_REG_CTRL2, 0xF5);
    drv_write_reg(*dev_out, DRV_REG_CTRL3, 0x80);

    /* Run auto-calibration */
    drv_write_reg(*dev_out, DRV_REG_GO, 0x01);
    uint8_t go = 1;
    for (int i = 0; i < 120; i++) {
        vTaskDelay(pdMS_TO_TICKS(10));
        if (drv_read_reg(*dev_out, DRV_REG_GO, &go) == ESP_OK && (go & 0x01) == 0) {
            break;
        }
    }

    uint8_t comp = 0, bemf = 0, period = 0;
    drv_read_reg(*dev_out, DRV_REG_STATUS, &status);
    drv_read_reg(*dev_out, DRV_REG_AUTOCALCOMP, &comp);
    drv_read_reg(*dev_out, DRV_REG_AUTOCALBEMF, &bemf);
    drv_read_reg(*dev_out, DRV_REG_LRA_PERIOD, &period);

    float freq_hz = (period > 0) ? (1000000.0f / ((float)period * 98.46f)) : 0.0f;
    bool cal_ok = ((status & 0x08) == 0); /* Bit 3 = DIAG_RESULT (0 = pass, 1 = fail) */

    /* Switch to Internal Trigger mode with LRA library (Library 6) */
    drv_write_reg(*dev_out, DRV_REG_LIB, 0x06);
    drv_write_reg(*dev_out, DRV_REG_MODE, 0x00);

    ESP_LOGI(TAG, "%s DRV2605L ONLINE (%s)! Status=0x%02X | Comp=0x%02X BEMF=0x%02X | Freq=%.1f Hz",
             side_name, cal_ok ? "LRA Cal OK" : "LRA Cal FAIL",
             status, comp, bemf, freq_hz);
    return true;
}

static void haptic_play(bool left, bool right, uint8_t effect_id)
{
    if (left && g_left_online) {
        drv_write_reg(g_drv_left, DRV_REG_WAVESEQ1, effect_id);
        drv_write_reg(g_drv_left, DRV_REG_WAVESEQ2, 0x00);
        drv_write_reg(g_drv_left, DRV_REG_GO, 0x01);
    }
    if (right && g_right_online) {
        drv_write_reg(g_drv_right, DRV_REG_WAVESEQ1, effect_id);
        drv_write_reg(g_drv_right, DRV_REG_WAVESEQ2, 0x00);
        drv_write_reg(g_drv_right, DRV_REG_GO, 0x01);
    }
}

/* ============================================================================
 * GPIO Optocouplers & ACC_SENSE
 * ============================================================================ */
static void inputs_init(void)
{
    gpio_config_t opto_cfg = {
        .pin_bit_mask = (1ULL << PIN_OPTO_L_TURN)  |
                        (1ULL << PIN_OPTO_R_TURN)  |
                        (1ULL << PIN_OPTO_REVERSE) |
                        (1ULL << PIN_OPTO_L_RED)   |
                        (1ULL << PIN_OPTO_R_RED)   |
                        (1ULL << PIN_OPTO_L_YEL)   |
                        (1ULL << PIN_OPTO_R_YEL),
        .mode         = GPIO_MODE_INPUT,
        .pull_up_en   = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };
    gpio_config(&opto_cfg);

    gpio_config_t acc_cfg = {
        .pin_bit_mask = (1ULL << PIN_ACC_SENSE),
        .mode         = GPIO_MODE_INPUT,
        .pull_up_en   = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };
    gpio_config(&acc_cfg);

    int64_t now = esp_timer_get_time();
    ESP_LOGI(TAG, "7-Channel Optocouplers (Active-LOW) & ACC_SENSE (GPIO 34) Initialized:");
    for (size_t i = 0; i < NUM_OPTOS; i++) {
        int lvl = gpio_get_level(g_optos[i].pin);
        g_optos[i].stable_level   = lvl;
        g_optos[i].last_raw       = lvl;
        g_optos[i].last_change_us = now;
        ESP_LOGI(TAG, "  -> %s: level=%d (%s)", g_optos[i].name, lvl, lvl == 0 ? "ACTIVE" : "IDLE");
    }

    int acc = gpio_get_level(PIN_ACC_SENSE);
    g_acc_stable = acc;
    g_acc_last   = acc;
    g_acc_chg_us = now;
    ESP_LOGI(TAG, "  -> ACC_SENSE    (GPIO34): level=%d (%s)", acc, acc ? "12V ON" : "OFF");
}

static void inputs_poll(void)
{
    int64_t now = esp_timer_get_time();
    const int64_t debounce_us = 25000; /* 25 ms */

    for (size_t i = 0; i < NUM_OPTOS; i++) {
        int raw = gpio_get_level(g_optos[i].pin);
        if (raw != g_optos[i].last_raw) {
            g_optos[i].last_raw       = raw;
            g_optos[i].last_change_us = now;
        } else if (raw != g_optos[i].stable_level && (now - g_optos[i].last_change_us) >= debounce_us) {
            g_optos[i].stable_level = raw;
            ESP_LOGI(TAG, "[OPTO] %s -> %s (level=%d)",
                     g_optos[i].name, raw == 0 ? "ACTIVE" : "IDLE", raw);
        }
    }

    int acc_raw = gpio_get_level(PIN_ACC_SENSE);
    if (acc_raw != g_acc_last) {
        g_acc_last   = acc_raw;
        g_acc_chg_us = now;
    } else if (acc_raw != g_acc_stable && (now - g_acc_chg_us) >= debounce_us) {
        g_acc_stable = acc_raw;
        ESP_LOGI(TAG, "[POWER] ACC_SENSE (GPIO34) -> %s (level=%d)",
                 acc_raw ? "HIGH (12V ON)" : "LOW (0V)", acc_raw);
    }
}

/* ============================================================================
 * TWAI CAN Driver (100.00 kbps Fault-Tolerant CAN)
 * ============================================================================ */
static void can_start_mode(bool bench_no_ack)
{
    if (g_twai_installed) {
        twai_stop();
        twai_driver_uninstall();
        g_twai_installed = false;
    }

    twai_mode_t mode = bench_no_ack ? TWAI_MODE_NO_ACK : TWAI_MODE_NORMAL;
    twai_general_config_t g_cfg = TWAI_GENERAL_CONFIG_DEFAULT(PIN_CAN_TX, PIN_CAN_RX, mode);
    g_cfg.rx_queue_len = 32;
    g_cfg.tx_queue_len = 20;

    /* 100.00 kbps @ 80 MHz APB: BRP=40 -> 1 MHz Tq, 1+15+4 = 20 Tq -> 100 kbps (80% sample) */
    twai_timing_config_t t_cfg = {
        .brp             = 40,
        .sjw             = 1,
        .tseg_1          = 15,
        .tseg_2          = 4,
        .triple_sampling = false,
    };
    twai_filter_config_t f_cfg = TWAI_FILTER_CONFIG_ACCEPT_ALL();

    if (twai_driver_install(&g_cfg, &t_cfg, &f_cfg) == ESP_OK && twai_start() == ESP_OK) {
        g_twai_installed  = true;
        g_twai_bench_mode = bench_no_ack;
        ESP_LOGI(TAG, "[CAN] TWAI @ 100 kbps ONLINE in %s mode (TX=GPIO%d, RX=GPIO%d)",
                 bench_no_ack ? "NO_ACK (Bench Loopback)" : "NORMAL",
                 PIN_CAN_TX, PIN_CAN_RX);
    } else {
        ESP_LOGE(TAG, "[CAN] TWAI init failed!");
    }
}

static bool can_send_raw(uint32_t id, uint8_t dlc,
                         uint8_t b0, uint8_t b1, uint8_t b2, uint8_t b3,
                         uint8_t b4, uint8_t b5, uint8_t b6, uint8_t b7)
{
    if (!g_twai_installed) return false;

    twai_message_t msg = { 0 };
    msg.identifier       = id;
    msg.data_length_code = dlc;
    msg.self             = g_twai_bench_mode ? 1 : 0;
    msg.data[0] = b0; msg.data[1] = b1; msg.data[2] = b2; msg.data[3] = b3;
    msg.data[4] = b4; msg.data[5] = b5; msg.data[6] = b6; msg.data[7] = b7;

    return (twai_transmit(&msg, pdMS_TO_TICKS(20)) == ESP_OK);
}

static void tx_6c0(uint8_t dlc, uint8_t b0, uint8_t b1, uint8_t b2,
                   uint8_t b3, uint8_t b4, uint8_t b5, uint8_t b6, uint8_t b7)
{
    can_send_raw(CAN_ID_DDP_TX, dlc, b0, b1, b2, b3, b4, b5, b6, b7);
}

static void can_print_status(void)
{
    if (!g_twai_installed) return;
    twai_status_info_t st;
    if (twai_get_status_info(&st) == ESP_OK) {
        const char *state_str = "UNKNOWN";
        switch (st.state) {
            case TWAI_STATE_STOPPED:    state_str = "STOPPED";    break;
            case TWAI_STATE_RUNNING:    state_str = "RUNNING";    break;
            case TWAI_STATE_BUS_OFF:    state_str = "BUS_OFF";    break;
            case TWAI_STATE_RECOVERING: state_str = "RECOVERING"; break;
        }
        ESP_LOGI(TAG, "[CAN] State=%s | TEC=%lu REC=%lu | BusErr=%lu | Ign=%d FIS=%d Sleep=%d",
                 state_str,
                 (unsigned long)st.tx_error_counter,
                 (unsigned long)st.rx_error_counter,
                 (unsigned long)st.bus_error_count,
                 g_ign_seen ? 1 : 0,
                 g_fis_active ? 1 : 0,
                 g_sleep_req ? 1 : 0);
    }
}

static void can_poll_rx(void)
{
    if (!g_twai_installed) return;

    twai_message_t rx;
    while (twai_receive(&rx, 0) == ESP_OK) {
        if (g_twai_bench_mode && rx.identifier == 0x439) {
            ESP_LOGI(TAG, "[CAN] TJA1055 LOOPBACK OK! ID=0x%03lX DLC=%d",
                     (unsigned long)rx.identifier, rx.data_length_code);
            continue;
        }

        if (rx.identifier == 0x271 && rx.data_length_code >= 1) {
            g_ign_seen = ((rx.data[0] & 0x02) != 0);
        }

        if (g_rx_sniffer_en) {
            char hex[32] = {0};
            int pos = 0;
            for (int i = 0; i < rx.data_length_code && i < 8; i++) {
                pos += snprintf(hex + pos, sizeof(hex) - pos, "%02X%s",
                                rx.data[i], (i + 1 < rx.data_length_code) ? " " : "");
            }
            ESP_LOGI(TAG, "[CAN RX] ID=0x%03lX [%d]: %s",
                     (unsigned long)rx.identifier, rx.data_length_code, hex);
        }

        /* Handle Cluster DDP / TP 1.6 Traffic on 0x6C1 */
        if (rx.identifier == CAN_ID_DDP_RX && rx.data_length_code >= 1) {
            uint8_t b0   = rx.data[0];
            uint8_t type = (b0 >> 4) & 0x0F;
            uint8_t sn   = b0 & 0x0F;

            if (b0 == 0xA3) {
                /* Cluster keep-alive -> reply A1 0F */
                tx_6c0(2, 0xA1, 0x0F, 0, 0, 0, 0, 0, 0);
            } else if (b0 == 0xA1) {
                g_got_a1 = 1;
            } else if (b0 == 0xA0) {
                g_got_a0 = 1;
                tx_6c0(6, 0xA1, 0x0F, 0x8A, 0xFF, 0x4A, 0xFF, 0, 0);
                g_sn = 0;
            } else if (type == 0x0B) {
                g_ack = sn;
            } else if (type == 0x09) {
                g_rnr = 1;
            } else if (type == 0x02 || type == 0x01) {
                uint8_t plen = (rx.data_length_code > 1) ? (rx.data_length_code - 1) : 0;
                if (g_rx_accum_len + plen <= sizeof(g_rx_accum)) {
                    memcpy(&g_rx_accum[g_rx_accum_len], &rx.data[1], plen);
                    g_rx_accum_len += plen;
                }
                if (type == 0x01) {
                    /* Final chunk -> send ACK and publish assembled message */
                    tx_6c0(1, (uint8_t)(0xB0 | ((sn + 1) & 0x0F)), 0, 0, 0, 0, 0, 0, 0);
                    memcpy(g_rx_msg, g_rx_accum, g_rx_accum_len);
                    g_rx_msg_len   = g_rx_accum_len;
                    g_rx_accum_len = 0;
                    g_rx_ready     = 1;
                }
            }
        }
    }
}

/* ============================================================================
 * Concert II Top-Line Radio Banner (Area A)
 * ============================================================================ */
static void send_radio_top_row(void)
{
    can_send_raw(0x439, 6, 0x19, 0x02, 0x40, 0x02, 0x00, 0x00, 0, 0);
    if (g_twai_bench_mode) {
        /* Single frame is enough to verify loopback cleanly */
        return;
    }
    esp_rom_delay_us(2000);
    can_send_raw(0x660, 8, 0x01, 0x01, 0x4A, 0x19, 0x2E, 0x27, 0x00, 0x00);
    esp_rom_delay_us(2000);
    can_send_raw(0x661, 8, 0x83, 0x01, 0x12, 0xA0, 0x00, 0x00, 0x00, 0x00);
    esp_rom_delay_us(2000);
    can_send_raw(0x663, 8, 0x01, 0x01, 0x12, 0xA0, 0x00, 0x00, 0x12, 0x00);
    esp_rom_delay_us(2000);
    can_send_raw(0x664, 8, 0x01, 0x02, 0x12, 0x00, 0x00, 0x00, 0x00, 0x00);
    esp_rom_delay_us(2000);
    can_send_raw(0x263, 8, 'A', 'U', 'D', 'I', ' ', ' ', 'T', 'T');
    esp_rom_delay_us(2000);
    can_send_raw(0x261, 8, 'H', 'E', 'L', 'L', 'O', ' ', ' ', ' ');
}

/* ============================================================================
 * TP 1.6 / DDP Fullscreen FIS Helpers
 * ============================================================================ */
static void tp16_delay_1ms(uint32_t *ms_counter)
{
    esp_rom_delay_us(1000);
    if (++(*ms_counter) >= 20) {
        *ms_counter = 0;
        vTaskDelay(1);
    }
}

static void service_ms_poll(uint32_t ms)
{
    uint32_t yield_cnt = 0;
    int64_t end = esp_timer_get_time() + ((int64_t)ms * 1000LL);
    while (esp_timer_get_time() < end) {
        can_poll_rx();
        tp16_delay_1ms(&yield_cnt);
    }
}

static bool tp16_send_frame(const uint8_t *p, uint8_t len)
{
    uint8_t off = 0;
    if (len == 0 || len > MAX_FRAME_PAYLOAD) return false;
    g_rx_ready = 0;

    while (1) {
        uint8_t rem  = len - off;
        uint8_t n    = (rem > 7) ? 7 : rem;
        bool    last = (rem <= 7);
        uint8_t f[7] = { 0, 0, 0, 0, 0, 0, 0 };
        for (uint8_t i = 0; i < n; i++) f[i] = p[off + i];

        g_ack = 0xFF;
        g_rnr = 0;
        tx_6c0((uint8_t)(n + 1), (uint8_t)((last ? 0x10 : 0x20) | (g_sn & 0x0F)),
               f[0], f[1], f[2], f[3], f[4], f[5], f[6]);
        g_sn = (g_sn + 1) & 0x0F;
        off += n;
        if (last) break;
        service_ms_poll(BODY_GAP_MS);
    }

    uint32_t yield_cnt = 0;
    int64_t deadline = esp_timer_get_time() + ((int64_t)ACK_TIMEOUT_MS * 1000LL);
    while (esp_timer_get_time() < deadline) {
        can_poll_rx();
        if (g_rnr) {
            g_rnr = 0;
            deadline = esp_timer_get_time() + ((int64_t)ACK_TIMEOUT_MS * 1000LL);
        }
        if (g_ack != 0xFF) {
            if (g_ack != g_sn) {
                g_sn = g_ack;
                return false;
            }
            service_ms_poll(2);
            return true;
        }
        tp16_delay_1ms(&yield_cnt);
    }
    return false;
}

static bool tp16_wait_msg(uint8_t b0, uint8_t b1, uint32_t timeout_ms)
{
    uint32_t yield_cnt = 0;
    int64_t deadline = esp_timer_get_time() + ((int64_t)timeout_ms * 1000LL);
    while (esp_timer_get_time() < deadline) {
        can_poll_rx();
        if (g_rx_ready) {
            g_rx_ready = 0;
            if (g_rx_msg_len >= 1 && g_rx_msg[0] == b0 &&
                (b1 == 0xFF || (g_rx_msg_len >= 2 && g_rx_msg[1] == b1))) {
                return true;
            }
        }
        tp16_delay_1ms(&yield_cnt);
    }
    return false;
}

static bool tp16_step(const uint8_t *msg, uint8_t len, uint8_t want0, uint8_t want1)
{
    if (!tp16_send_frame(msg, len)) return false;
    if (want0 != 0xFF) {
        if (!tp16_wait_msg(want0, want1, MSG_TIMEOUT_MS)) return false;
    }
    service_ms_poll(STEP_GAP_MS);
    return true;
}

static bool tp16_commit(void)
{
    static const uint8_t m_commit[] = { 0x39 };
    return tp16_send_frame(m_commit, sizeof(m_commit));
}

static bool tp16_keepalive_a3(void)
{
    g_got_a1 = 0;
    tx_6c0(1, 0xA3, 0, 0, 0, 0, 0, 0, 0);
    uint32_t yield_cnt = 0;
    int64_t deadline = esp_timer_get_time() + 35000LL;
    while (esp_timer_get_time() < deadline) {
        can_poll_rx();
        if (g_got_a1) return true;
        tp16_delay_1ms(&yield_cnt);
    }
    return false;
}

static bool fis_write_text(uint8_t flags, uint8_t x, uint8_t y, const char *txt)
{
    uint8_t slen = (uint8_t)strlen(txt);
    uint8_t buf[40];
    if (slen + 5 > sizeof(buf)) return false;
    buf[0] = 0x57;
    buf[1] = slen + 3;
    buf[2] = flags;
    buf[3] = x;
    buf[4] = y;
    memcpy(&buf[5], txt, slen);
    return tp16_send_frame(buf, slen + 5);
}

static void fis_claim_and_draw_demo(void)
{
    if (g_twai_bench_mode) {
        ESP_LOGW(TAG, "[FIS] Switch to NORMAL mode ([n]) before drawing to cluster.");
        return;
    }

    static const uint8_t m15[]     = { 0x15, 0x02, 0x01, 0x02, 0x00, 0x00 };
    static const uint8_t m01_200[] = { 0x01, 0x02, 0x00 };
    static const uint8_t m01_201[] = { 0x01, 0x02, 0x01 };
    static const uint8_t m01_100[] = { 0x01, 0x01, 0x00 };
    static const uint8_t m08[]     = { 0x08 };
    static const uint8_t m09[]     = { 0x09, 0x20, 0x00, 0x50, 0x07, 0x12,
                                       'N','A','V','L','L','-','0','2','0','0', 0x00 };
    static const uint8_t m24[]     = { 0x24 };
    static const uint8_t m28[]     = { 0x28 };
    static const uint8_t m20[]     = { 0x20, 0x3B, 0xA0, 0x00 };
    static const uint8_t m_claim[] = { 0x52, 0x05, 0x82, 0x00, 0x00, 0x40, 0x58 };

    ESP_LOGI(TAG, "[FIS] Step 1: Opening TP 1.6 Channel (0x6C0/0x6C1)...");
    g_sn = 0;
    g_got_a1 = 0;
    bool opened = false;
    for (int tries = 0; tries < 10; tries++) {
        tx_6c0(6, 0xA0, 0x0F, 0x8A, 0xFF, 0x4A, 0xFF, 0, 0);
        service_ms_poll(80);
        if (g_got_a1 || g_got_a0) {
            opened = true;
            break;
        }
    }
    if (!opened) {
        ESP_LOGW(TAG, "[FIS] Channel open timeout (cluster not responding on 0x6C1)");
        return;
    }

    tp16_step(m15, sizeof(m15), 0x00, 0x01);
    tp16_step(m01_200, sizeof(m01_200), 0x00, 0x01);
    for (int i = 0; i < 4; i++) tp16_keepalive_a3();
    tp16_step(m01_201, sizeof(m01_201), 0x00, 0x01);
    tp16_step(m01_100, sizeof(m01_100), 0xFF, 0xFF);
    tp16_step(m08, sizeof(m08), 0x09, 0xFF);
    tp16_step(m09, sizeof(m09), 0xFF, 0xFF);
    tp16_step(m24, sizeof(m24), 0x25, 0x00);
    for (int i = 0; i < 4; i++) tp16_keepalive_a3();
    tp16_step(m28, sizeof(m28), 0x29, 0xFF);
    tp16_step(m20, sizeof(m20), 0x21, 0x3B);

    /* Refresh RNS-E NM keep-alive before claiming canvas */
    can_send_raw(0x436, 6, 0x36, 0x02, 0xC0, 0x01, 0x00, 0x00, 0, 0);
    esp_rom_delay_us(2000);
    can_send_raw(0x43B, 6, 0x08, 0x02, 0xC0, 0x01, 0x00, 0x00, 0, 0);
    esp_rom_delay_us(2000);
    can_send_raw(0x604, 8, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00);
    service_ms_poll(5);

    ESP_LOGI(TAG, "[FIS] Step 4: Claiming Fullscreen Canvas (64x88) & Drawing...");
    if (!tp16_send_frame(m_claim, sizeof(m_claim))) {
        ESP_LOGW(TAG, "[FIS] Claim frame failed");
        return;
    }
    if (!tp16_wait_msg(0x53, 0xFF, 200)) {
        ESP_LOGW(TAG, "[FIS] No 0x53 region status response");
        return;
    }

    g_fis_active = true;
    fis_write_text(0x22, 0, 10, "NW  500m");
    tp16_commit();
    service_ms_poll(10);
    fis_write_text(0x22, 0, 56, "AUDI TT");
    tp16_commit();
    ESP_LOGI(TAG, "[FIS] SUCCESS! 'NW / 500 m / AUDI TT' Committed & Locked!");
}

static void fis_release_and_clear(void)
{
    g_tx_radio_enabled = false;
    if (!g_twai_bench_mode && g_fis_active) {
        static const uint8_t m_rel[] = { 0x52, 0x05, 0x00, 0x00, 0x00, 0x40, 0x58 };
        tp16_send_frame(m_rel, sizeof(m_rel));
        tp16_commit();
        service_ms_poll(10);
        tx_6c0(1, 0xA8, 0, 0, 0, 0, 0, 0, 0);
    }
    g_fis_active = false;
    ESP_LOGI(TAG, "[FIS] Released FIS Canvas & Paused Radio TX");
}

/* ============================================================================
 * UART0 (Console) & UART2 (J1 Pins 17 & 18 External Serial)
 * ============================================================================ */
static void uarts_init(void)
{
    /* Install UART0 driver for non-blocking console key reads */
    const uart_config_t u0_cfg = {
        .baud_rate  = 115200,
        .data_bits  = UART_DATA_8_BITS,
        .parity     = UART_PARITY_DISABLE,
        .stop_bits  = UART_STOP_BITS_1,
        .flow_ctrl  = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    ESP_ERROR_CHECK(uart_driver_install(UART_CONSOLE_PORT, 256, 0, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(UART_CONSOLE_PORT, &u0_cfg));

    /* Install UART2 driver (J1 Pin 17 = TX, J1 Pin 18 = RX) */
    const uart_config_t u2_cfg = {
        .baud_rate  = UART2_BAUD,
        .data_bits  = UART_DATA_8_BITS,
        .parity     = UART_PARITY_DISABLE,
        .stop_bits  = UART_STOP_BITS_1,
        .flow_ctrl  = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    ESP_ERROR_CHECK(uart_driver_install(UART2_PORT, 512, 0, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(UART2_PORT, &u2_cfg));
    ESP_ERROR_CHECK(uart_set_pin(UART2_PORT, PIN_UART2_TX, PIN_UART2_RX,
                                 UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
    ESP_LOGI(TAG, "[UART2] ONLINE @ %d baud (TX=GPIO%d / J1-17, RX=GPIO%d / J1-18)",
             UART2_BAUD, PIN_UART2_TX, PIN_UART2_RX);
}

static void uart2_poll_rx(void)
{
    uint8_t buf[128];
    int len = uart_read_bytes(UART2_PORT, buf, sizeof(buf) - 1, 0);
    if (len > 0) {
        buf[len] = '\0';
        /* Trim trailing CR/LF for clean log output */
        while (len > 0 && (buf[len - 1] == '\r' || buf[len - 1] == '\n')) {
            buf[--len] = '\0';
        }
        ESP_LOGI(TAG, "[UART2 RX] (%d bytes): %s", len, (char *)buf);
    }
}

static void uart2_test_ping(void)
{
    const char *msg = "TT_UART2_PING\r\n";
    uart_write_bytes(UART2_PORT, msg, strlen(msg));
    ESP_LOGI(TAG, "[UART2 TX] Sent: TT_UART2_PING");

    uint8_t rx[128] = {0};
    int len = uart_read_bytes(UART2_PORT, rx, sizeof(rx) - 1, pdMS_TO_TICKS(150));
    if (len > 0) {
        while (len > 0 && (rx[len - 1] == '\r' || rx[len - 1] == '\n')) {
            rx[--len] = '\0';
        }
        ESP_LOGI(TAG, "[UART2 RX] LOOPBACK / REPLY OK (%d bytes): %s", len, (char *)rx);
    } else {
        ESP_LOGW(TAG, "[UART2] TX sent — no RX within 150 ms (if using Laptop 2, check its terminal)");
    }
}

/* ============================================================================
 * Steering Wheel Haptic Cycle Mode ([h])
 * ============================================================================ */
static void wheel_cycle_tick(void)
{
    if (!g_wheel_cycle_en) return;
    int64_t now = esp_timer_get_time();
    if ((now - g_wheel_last_us) < 1200000LL) return; /* 1.2 s interval */
    g_wheel_last_us = now;

    switch (g_wheel_cycle_step) {
        case 0:
            ESP_LOGI(TAG, "[WHEEL TEST 1/7] LEFT  - Gentle Click (Effect 1)");
            haptic_play(true, false, 1);
            break;
        case 1:
            ESP_LOGI(TAG, "[WHEEL TEST 2/7] RIGHT - Gentle Click (Effect 1)");
            haptic_play(false, true, 1);
            break;
        case 2:
            ESP_LOGI(TAG, "[WHEEL TEST 3/7] LEFT  - Double Pulse BSD Warn (Effect 14)");
            haptic_play(true, false, 14);
            break;
        case 3:
            ESP_LOGI(TAG, "[WHEEL TEST 4/7] RIGHT - Double Pulse BSD Warn (Effect 14)");
            haptic_play(false, true, 14);
            break;
        case 4:
            ESP_LOGI(TAG, "[WHEEL TEST 5/7] LEFT  - Strong Buzz (Effect 47)");
            haptic_play(true, false, 47);
            break;
        case 5:
            ESP_LOGI(TAG, "[WHEEL TEST 6/7] RIGHT - Strong Buzz (Effect 47)");
            haptic_play(false, true, 47);
            break;
        case 6:
            ESP_LOGI(TAG, "[WHEEL TEST 7/7] DUAL  - Simultaneous Strong Buzz (Effect 47)");
            haptic_play(true, true, 47);
            break;
    }
    g_wheel_cycle_step = (g_wheel_cycle_step + 1) % 7;
}

/* ============================================================================
 * Console Command Handler
 * ============================================================================ */
static void print_banner(void)
{
    ESP_LOGI(TAG, "======================================================");
    ESP_LOGI(TAG, " Audi TT 8N Bench & Vehicle Verification Console:");
    ESP_LOGI(TAG, "   12V Optos : D25=L_Turn, D26=R_Turn, D33=Reverse");
    ESP_LOGI(TAG, "   5V Optos  : D27=L_Red, D32=R_Red, D5=L_Yel, D4=R_Yel");
    ESP_LOGI(TAG, "   ACC Sense : GPIO 34 (Live state-change logging ON)");
    ESP_LOGI(TAG, "   Keys [1-5]: Manual Haptic Pattern Overrides");
    ESP_LOGI(TAG, "   [h] Toggle Steering Wheel Haptic Cycle Test Mode");
    ESP_LOGI(TAG, "   [b] CAN Bench NO_ACK Loopback  | [n] CAN Normal Bus");
    ESP_LOGI(TAG, "   [t] Toggle 800ms Top-Line TX   | [r] Toggle RX Sniffer");
    ESP_LOGI(TAG, "   [d] Draw Fullscreen FIS Banner | [c] Release FIS & Radio");
    ESP_LOGI(TAG, "   [p] Test Power-Down Cleanup    | [s] Print TWAI Status");
    ESP_LOGI(TAG, "   [u] UART2 Ping Test (115200, TX=GPIO17, RX=GPIO16)");
    ESP_LOGI(TAG, "======================================================");
}

static void handle_console_key(uint8_t ch)
{
    switch (ch) {
        case '1':
            ESP_LOGI(TAG, "[HAPTIC] Manual 1: Left Gentle Click");
            haptic_play(true, false, 1);
            break;
        case '2':
            ESP_LOGI(TAG, "[HAPTIC] Manual 2: Right Gentle Click");
            haptic_play(false, true, 1);
            break;
        case '3':
            ESP_LOGI(TAG, "[HAPTIC] Manual 3: Left Double Pulse BSD Warn");
            haptic_play(true, false, 14);
            break;
        case '4':
            ESP_LOGI(TAG, "[HAPTIC] Manual 4: Right Double Pulse BSD Warn");
            haptic_play(false, true, 14);
            break;
        case '5':
            ESP_LOGI(TAG, "[HAPTIC] Manual 5: Dual Strong Buzz");
            haptic_play(true, true, 47);
            break;
        case 'h':
        case 'H':
            g_wheel_cycle_en = !g_wheel_cycle_en;
            g_wheel_cycle_step = 0;
            g_wheel_last_us = 0;
            ESP_LOGI(TAG, "[WHEEL TEST] Haptic Cycle Mode %s",
                     g_wheel_cycle_en ? "ENABLED (press [h] to stop)" : "STOPPED");
            break;
        case 'b':
        case 'B':
            can_start_mode(true);
            break;
        case 'n':
        case 'N':
            can_start_mode(false);
            break;
        case 't':
        case 'T':
            g_tx_radio_enabled = !g_tx_radio_enabled;
            g_radio_last_us = 0;
            ESP_LOGI(TAG, "[CAN] Periodic 800ms TX %s",
                     g_tx_radio_enabled ? "ENABLED" : "PAUSED");
            break;
        case 'r':
        case 'R':
            g_rx_sniffer_en = !g_rx_sniffer_en;
            ESP_LOGI(TAG, "[CAN] RX Sniffer %s", g_rx_sniffer_en ? "ENABLED" : "PAUSED");
            break;
        case 'd':
        case 'D':
            fis_claim_and_draw_demo();
            break;
        case 'c':
        case 'C':
            fis_release_and_clear();
            break;
        case 'p':
        case 'P':
            ESP_LOGI(TAG, "[POWER] Running Power-Down Cleanup Test...");
            fis_release_and_clear();
            break;
        case 's':
        case 'S':
            can_print_status();
            break;
        case 'u':
        case 'U':
            uart2_test_ping();
            break;
        default:
            break;
    }
}

/* ============================================================================
 * Main Application Entry
 * ============================================================================ */
void app_main(void)
{
    uarts_init();
    print_banner();

    ESP_LOGI(TAG, "[Core 1] Initializing Dual DRV2605L I2C Master Buses...");
    g_left_online  = drv_init_channel(I2C_LEFT_PORT,  I2C_LEFT_SDA,  I2C_LEFT_SCL,
                                      "LEFT",  &g_i2c_left_bus,  &g_drv_left);
    g_right_online = drv_init_channel(I2C_RIGHT_PORT, I2C_RIGHT_SDA, I2C_RIGHT_SCL,
                                      "RIGHT", &g_i2c_right_bus, &g_drv_right);

    inputs_init();

    ESP_LOGI(TAG, "[Core 1] Initializing TWAI CAN (100 kbps) in Bench Loopback...");
    can_start_mode(true);

    ESP_LOGI(TAG, "[Core 1] Running startup haptic chime & dual-motor load check...");
    haptic_play(true, false, 1);
    vTaskDelay(pdMS_TO_TICKS(180));
    haptic_play(false, true, 1);
    vTaskDelay(pdMS_TO_TICKS(220));
    haptic_play(true, true, 47);

    while (1) {
        /* 1. Poll USB-C console keys (non-blocking) */
        uint8_t key = 0;
        if (uart_read_bytes(UART_CONSOLE_PORT, &key, 1, 0) > 0) {
            handle_console_key(key);
        }

        /* 2. Poll UART2 RX (prints live messages from Laptop 2 / TEYES) */
        uart2_poll_rx();

        /* 3. Poll 7 optocouplers + ACC_SENSE */
        inputs_poll();

        /* 4. Poll CAN RX */
        can_poll_rx();

        /* 5. Periodic 800 ms Radio / Loopback TX */
        if (g_tx_radio_enabled) {
            int64_t now = esp_timer_get_time();
            if ((now - g_radio_last_us) >= 800000LL) {
                g_radio_last_us = now;
                send_radio_top_row();
            }
        }

        /* 6. Steering wheel haptic cycle test */
        wheel_cycle_tick();

        /* Yield 10 ms to keep IDLE0/IDLE1 watchdogs happy */
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}
