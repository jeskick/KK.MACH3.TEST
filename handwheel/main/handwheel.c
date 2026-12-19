/*
 * 手轮板。ESP32-S3 N16R8，2 寸 ST7789。
 * 屏幕引脚见 pins.h。轴选择、倍率和急停已经接线。
 * 编码器、按键还没接时，屏幕上对应位置保持空档。
 *
 *   pio run -t upload
 *   pio device monitor
 */

#include <stdio.h>
#include <string.h>

#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "driver/rmt_encoder.h"
#include "driver/rmt_tx.h"
#include "driver/spi_master.h"
#include "esp_lcd_panel_io.h"
#include "esp_lcd_panel_ops.h"
#include "esp_lcd_panel_st7789.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_now.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs_flash.h"
#include "pins.h"

#include "../font8x8_basic.h"

#define LCD_W 240
#define LCD_H 320
#define TAG "handwheel"

#define LINK_CHANNEL 6

static esp_lcd_panel_handle_t panel;
static esp_lcd_panel_io_handle_t lcd_io;
static uint16_t line_buf[LCD_W * 32];
static bool link_ready;
static uint8_t link_seq;
static int8_t link_rssi = -127;
static uint32_t link_packets;
static uint32_t link_last_ms;
static bool mach3_ok;
static portMUX_TYPE link_mux = portMUX_INITIALIZER_UNLOCKED;

typedef struct __attribute__((packed)) {
    uint8_t magic0;
    uint8_t magic1;
    uint8_t type;
    uint8_t seq;
    uint8_t has_coord;
    uint8_t flags;
    int32_t x;
    int32_t y;
    int32_t z;
    uint16_t feed;
    uint16_t spindle;
    int32_t mx;
    int32_t my;
    int32_t mz;
} link_pkt_t;

static link_pkt_t link_rx;
static volatile bool link_rx_new;

static float coord_x, coord_y, coord_z;
static float coord_mx, coord_my, coord_mz;
static int feed, spindle;
static volatile int32_t encoder;
static volatile uint8_t enc_prev;
static const DRAM_ATTR int8_t enc_table[16] = {
    0, -1, 1, 0,
    1, 0, 0, -1,
    -1, 0, 0, 1,
    0, 1, -1, 0,
};

static void lcd_flush(void)
{
    if (lcd_io != NULL) {
        esp_lcd_panel_io_tx_param(lcd_io, 0x00, NULL, 0);
    }
}

static void service_fast(void);
static uint32_t now_ms(void);

static void lcd_fill(uint16_t color)
{
    for (int i = 0; i < LCD_W; i++) {
        line_buf[i] = color;
    }
    for (int y = 0; y < LCD_H; y++) {
        esp_lcd_panel_draw_bitmap(panel, 0, y, LCD_W, y + 1, line_buf);
        service_fast();
    }
    lcd_flush();
}

static void fill_rect(int x, int y, int w, int h, uint16_t color)
{
    if (x < 0) {
        w += x;
        x = 0;
    }
    if (y < 0) {
        h += y;
        y = 0;
    }
    if (x >= LCD_W || y >= LCD_H || w <= 0 || h <= 0) {
        return;
    }
    if (x + w > LCD_W) {
        w = LCD_W - x;
    }
    if (y + h > LCD_H) {
        h = LCD_H - y;
    }
    for (int i = 0; i < w; i++) {
        line_buf[i] = color;
    }
    lcd_flush();
    for (int row = 0; row < h; row++) {
        esp_lcd_panel_draw_bitmap(panel, x, y + row, x + w, y + row + 1, line_buf);
        service_fast();
    }
    lcd_flush();
}

static void fit_text(char *dst, int cols, const char *src, bool center)
{
    int n = 0;
    while (src[n] != '\0' && n < cols) {
        n++;
    }
    int left = center ? (cols - n) / 2 : 0;
    for (int i = 0; i < cols; i++) {
        dst[i] = ' ';
    }
    for (int i = 0; i < n; i++) {
        dst[left + i] = src[i];
    }
    dst[cols] = '\0';
}

static void draw_glyphs(int x, int y, const char *text, int cols, int cw, int ch,
                        uint16_t fg, uint16_t bg)
{
    const int width = cols * cw;
    if (cols <= 0 || cw <= 0 || ch <= 0 || ch > 32 || width > LCD_W) {
        return;
    }
    lcd_flush();
    for (int i = 0; i < width * ch; i++) {
        line_buf[i] = bg;
    }
    for (int n = 0; n < cols; n++) {
        unsigned char chv = (unsigned char)text[n];
        if (chv > 127) {
            chv = ' ';
        }
        const uint8_t *glyph = (const uint8_t *)font8x8_basic[chv];
        for (int row = 0; row < 8; row++) {
            uint8_t bits = glyph[row];
            int y0 = row * ch / 8;
            int y1 = (row + 1) * ch / 8;
            for (int col = 0; col < 8; col++) {
                if ((bits & (0x01 << col)) == 0) {
                    continue;
                }
                int x0 = col * cw / 8;
                int x1 = (col + 1) * cw / 8;
                for (int py = y0; py < y1; py++) {
                    for (int px = x0; px < x1; px++) {
                        line_buf[py * width + n * cw + px] = fg;
                    }
                }
            }
        }
    }
    esp_lcd_panel_draw_bitmap(panel, x, y, x + width, y + ch, line_buf);
    lcd_flush();
}

static void draw_band(int y, int h, const char *text, int cols, int cw, int ch,
                      uint16_t fg, uint16_t bg, bool center)
{
    char fitted[16];
    if (cols > 15) {
        cols = 15;
    }
    fit_text(fitted, cols, text, center);
    fill_rect(0, y, LCD_W, h, bg);
    int width = cols * cw;
    int x = (LCD_W - width) / 2;
    int ty = y + (h - ch) / 2;
    if (ty < y) {
        ty = y;
    }
    draw_glyphs(x, ty, fitted, cols, cw, ch, fg, bg);
}

static void lcd_start(void)
{
    gpio_config_t bl = {
        .pin_bit_mask = 1ULL << PIN_LCD_BL,
        .mode = GPIO_MODE_OUTPUT,
    };
    ESP_ERROR_CHECK(gpio_config(&bl));
    gpio_set_level(PIN_LCD_BL, 1);

    spi_bus_config_t bus = {
        .sclk_io_num = PIN_LCD_SCLK,
        .mosi_io_num = PIN_LCD_MOSI,
        .miso_io_num = -1,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = sizeof(line_buf),
    };
    ESP_ERROR_CHECK(spi_bus_initialize(SPI2_HOST, &bus, SPI_DMA_DISABLED));

    esp_lcd_panel_io_spi_config_t io_cfg = {
        .cs_gpio_num = PIN_LCD_CS,
        .dc_gpio_num = PIN_LCD_DC,
        .spi_mode = 0,
        .pclk_hz = 16 * 1000 * 1000,
        .trans_queue_depth = 4,
        .lcd_cmd_bits = 8,
        .lcd_param_bits = 8,
    };
    ESP_ERROR_CHECK(esp_lcd_new_panel_io_spi((esp_lcd_spi_bus_handle_t)SPI2_HOST, &io_cfg, &lcd_io));

    esp_lcd_panel_dev_config_t cfg = {
        .reset_gpio_num = PIN_LCD_RST,
        .rgb_ele_order = LCD_RGB_ELEMENT_ORDER_RGB,
        .bits_per_pixel = 16,
    };
    ESP_ERROR_CHECK(esp_lcd_new_panel_st7789(lcd_io, &cfg, &panel));
    ESP_ERROR_CHECK(esp_lcd_panel_reset(panel));
    ESP_ERROR_CHECK(esp_lcd_panel_init(panel));
    ESP_ERROR_CHECK(esp_lcd_panel_invert_color(panel, true));
    ESP_ERROR_CHECK(esp_lcd_panel_disp_on_off(panel, true));
    lcd_fill(0x0000);
}

static int switch_pos(int p1, int p2, int p3, int p4)
{
    if (gpio_get_level(p1) == 0) {
        return 1;
    }
    if (gpio_get_level(p2) == 0) {
        return 2;
    }
    if (gpio_get_level(p3) == 0) {
        return 3;
    }
    if (gpio_get_level(p4) == 0) {
        return 4;
    }
    return 0;
}

/* 毛刺比手拧快得多。一整串靠在一起的沿只留打断前的计数，避免停在格边上自己往一个方向加。 */
#define ENC_BURST_CYCLES 36000u
static volatile uint32_t enc_edge_cycle;
static volatile int32_t enc_burst_base;

static inline uint32_t IRAM_ATTR enc_cycle(void)
{
    uint32_t ccount;
    __asm__ volatile("rsr.ccount %0" : "=a"(ccount));
    return ccount;
}

static void IRAM_ATTR enc_isr(void *arg)
{
    (void)arg;
    uint32_t cyc = enc_cycle();
    uint8_t now = (uint8_t)((gpio_get_level(PIN_ENC_A) << 1) | gpio_get_level(PIN_ENC_B));
    uint32_t dt = cyc - enc_edge_cycle;
    if (enc_edge_cycle != 0 && dt < ENC_BURST_CYCLES) {
        encoder = enc_burst_base;
        enc_prev = now;
        return;
    }
    enc_edge_cycle = cyc;
    enc_burst_base = encoder;
    encoder += enc_table[(enc_prev << 2) | now];
    enc_prev = now;
}

/* 满 4 个计数才算一格。单独一格要稳住再发出去。
 * 刚记上一格又退回两下，就是停在触点上的抖动，把这一格收回。
 * 不然插件会按住这个方向一直点动，直到反向转一下才停。 */
static int32_t enc_mark;
static int32_t enc_seen;
static uint32_t enc_seen_ms;
static int8_t enc_take_dir;
static uint32_t enc_take_ms;

static int16_t wheel_detents(void)
{
    int32_t pos = encoder;
    int32_t moved = pos - enc_mark;
    if (moved >= 4 || moved <= -4) {
        int32_t steps = moved / 4;
        int32_t next = enc_mark + steps * 4;
        if (steps >= 2 || steps <= -2) {
            enc_mark = next;
            enc_seen = next;
            enc_seen_ms = now_ms();
            enc_take_dir = steps > 0 ? 1 : -1;
            enc_take_ms = enc_seen_ms;
        } else if (next != enc_seen) {
            enc_seen = next;
            enc_seen_ms = now_ms();
        } else if ((uint32_t)(now_ms() - enc_seen_ms) >= 15) {
            enc_mark = next;
            enc_take_dir = steps > 0 ? 1 : -1;
            enc_take_ms = now_ms();
        }
    } else {
        enc_seen = enc_mark;
        if (enc_take_dir > 0 && (uint32_t)(now_ms() - enc_take_ms) <= 100 && pos <= enc_mark - 2) {
            enc_mark -= 4;
            enc_seen = enc_mark;
            enc_take_dir = 0;
        } else if (enc_take_dir < 0 && (uint32_t)(now_ms() - enc_take_ms) <= 100 && pos >= enc_mark + 2) {
            enc_mark += 4;
            enc_seen = enc_mark;
            enc_take_dir = 0;
        }
    }
    return (int16_t)(enc_mark / 4);
}

static void inputs_start(void)
{
    const int pins[] = {
        PIN_SWA_1, PIN_SWA_2, PIN_SWA_3, PIN_SWA_4,
        PIN_SWB_1, PIN_SWB_2, PIN_SWB_3, PIN_SWB_4,
        PIN_KEY1, PIN_KEY2, PIN_KEY3, PIN_KEY4, PIN_KEY5, PIN_KEY6, PIN_KEY7, PIN_KEY8,
        PIN_ESTOP,
    };
    uint64_t mask = 0;
    for (size_t i = 0; i < sizeof(pins) / sizeof(pins[0]); i++) {
        mask |= 1ULL << pins[i];
    }
    gpio_config_t in = {
        .pin_bit_mask = mask,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&in));
    /* A/B 已经有外部分压，内部上拉会把低电平抬到门槛附近，停住时自己跳。 */
    gpio_config_t enc = {
        .pin_bit_mask = (1ULL << PIN_ENC_A) | (1ULL << PIN_ENC_B),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_ANYEDGE,
    };
    ESP_ERROR_CHECK(gpio_config(&enc));
    enc_prev = (uint8_t)((gpio_get_level(PIN_ENC_A) << 1) | gpio_get_level(PIN_ENC_B));
    /* 画屏幕和读菜单时主循环会停一下。拨轮用中断计数，快转才不会丢格。 */
    ESP_ERROR_CHECK(gpio_install_isr_service(ESP_INTR_FLAG_IRAM));
    ESP_ERROR_CHECK(gpio_isr_handler_add(PIN_ENC_A, enc_isr, NULL));
    ESP_ERROR_CHECK(gpio_isr_handler_add(PIN_ENC_B, enc_isr, NULL));
}

static uint32_t now_ms(void)
{
    return (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);
}

static void link_recv(const esp_now_recv_info_t *info, const uint8_t *data, int len)
{
    if (data == NULL || len < (int)sizeof(link_pkt_t)) {
        return;
    }
    if (data[0] != 0xA5 || data[1] != 0x5A || data[2] != 1) {
        return;
    }
    link_pkt_t pkt;
    memcpy(&pkt, data, sizeof(pkt));
    taskENTER_CRITICAL(&link_mux);
    link_rx = pkt;
    link_rx_new = true;
    if (info != NULL && info->rx_ctrl != NULL) {
        link_rssi = info->rx_ctrl->rssi;
    }
    taskEXIT_CRITICAL(&link_mux);
}

static uint8_t ctrl_axis = 0x06;
static uint8_t ctrl_step = 0x0D;
static uint8_t ctrl_btn;
static const char *ctrl_axis_name = "OFF";
static const char *ctrl_step_name = "x1";
static const char *ctrl_btn_name = "----";

/* 换档时触点会先全部松开。这段时间保持上一档，避免 Mach3 被中间的空档打断。
 * 新档连续读到三次才切换。 */
static int hold_pos(int raw, int *held, int *seen, int *count)
{
    if (raw == 0) {
        *seen = 0;
        *count = 0;
        return *held;
    }
    if (raw == *held) {
        *seen = raw;
        *count = 0;
        return *held;
    }
    if (raw != *seen) {
        *seen = raw;
        *count = 1;
        return *held;
    }
    *count += 1;
    if (*count >= 3) {
        *held = raw;
        *count = 0;
    }
    return *held;
}

static void read_controls(void)
{
    static int axis_held, axis_seen, axis_count;
    static int step_held, step_seen, step_count;
    int axis = hold_pos(switch_pos(PIN_SWA_1, PIN_SWA_2, PIN_SWA_3, PIN_SWA_4),
                        &axis_held, &axis_seen, &axis_count);
    static const uint8_t axis_code[] = {0x06, 0x06, 0x11, 0x12, 0x13};
    static const char *axis_name[] = {"----", "OFF", "X", "Y", "Z"};
    ctrl_axis = axis_code[axis];
    ctrl_axis_name = axis_name[axis];

    int step = hold_pos(switch_pos(PIN_SWB_1, PIN_SWB_2, PIN_SWB_3, PIN_SWB_4),
                        &step_held, &step_seen, &step_count);
    /* 插件按这个字节设点动速度，只有 2%、5%、10%、30%、60%、100%。
     * 标准档保持 5%。没有 4% 和 20%，所以最小仍是 2%，快速用 30%，快移用 60%。 */
    static const uint8_t step_code[] = {0x0D, 0x0D, 0x0E, 0x10, 0x1A};
    static const char *step_name[] = {"----", "2%", "5%", "30%", "60%"};
    ctrl_step = step_code[step];
    ctrl_step_name = step_name[step];

    static const struct {
        int pin;
        uint8_t code;
        const char *name;
    } keys[] = {
        {PIN_KEY1, 0x01, "RESET"},
        {PIN_KEY2, 0x02, "STOP"},
        {PIN_KEY3, 0x03, "START"},
        {PIN_KEY4, 0x04, "FEED+"},
        {PIN_KEY5, 0x05, "FEED-"},
        {PIN_KEY6, 0x08, "HOME"},
        {PIN_KEY7, 0x00, "----"},
        {PIN_KEY8, 0x0A, "GO ZERO"},
    };
    uint8_t raw = 0;
    const char *raw_name = "----";
    for (size_t i = 0; i < sizeof(keys) / sizeof(keys[0]); i++) {
        if (keys[i].code == 0) {
            continue;
        }
        if (gpio_get_level(keys[i].pin) == 0) {
            raw = keys[i].code;
            raw_name = keys[i].name;
            break;
        }
    }
    /* 触点会抖动。新状态连续稳定 20 ms 才采纳，按下后再保持至少 50 ms，
     * 避免按下和松开挤在同一包里，Mach3 根本看不到这一下。 */
    static uint8_t stable;
    static const char *stable_name = "----";
    static uint8_t pending = 0xFF;
    static uint32_t pending_ms;
    static uint32_t down_ms;
    uint32_t now = now_ms();
    if (raw != pending) {
        pending = raw;
        pending_ms = now;
    }
    if (raw != stable && (uint32_t)(now - pending_ms) >= 20) {
        bool release_too_soon = stable != 0 && raw == 0 && (uint32_t)(now - down_ms) < 50;
        if (!release_too_soon) {
            stable = raw;
            stable_name = raw == 0 ? "----" : raw_name;
            if (stable != 0) {
                down_ms = now;
            }
        }
    }
    ctrl_btn = stable;
    ctrl_btn_name = stable_name;
}

static volatile uint8_t tx_busy;
static uint32_t tx_started_ms;
static uint32_t last_ctrl_ms;
static volatile uint8_t sent_axis, sent_step, sent_btn, sent_estop;
static volatile int16_t sent_wheel;
static volatile bool ctrl_sent;
static uint8_t estop_left;
static uint8_t btn_left;

static volatile uint8_t tx_axis, tx_step, tx_btn, tx_estop;
static volatile int16_t tx_wheel;

static void link_tx_done(const uint8_t *mac, esp_now_send_status_t status)
{
    (void)mac;
    if (status == ESP_NOW_SEND_SUCCESS) {
        sent_axis = tx_axis;
        sent_step = tx_step;
        sent_btn = tx_btn;
        sent_estop = tx_estop;
        sent_wheel = tx_wheel;
        ctrl_sent = true;
    }
    tx_busy = 0;
}

static void link_send_controls(void)
{
    /* 发送完成回调丢了的话，tx_busy 会一直占着，后面的停和反向都发不出去。 */
    if (tx_busy && (uint32_t)(now_ms() - tx_started_ms) > 80) {
        tx_busy = 0;
    }
    if (!link_ready || tx_busy) {
        return;
    }
    int16_t detents = wheel_detents();
    /* 常闭断开或按下为高，和屏幕上的 OPEN 是同一个状态。 */
    uint8_t estop = gpio_get_level(PIN_ESTOP) != 0 ? 1 : 0;
    uint32_t now = now_ms();
    bool changed = !ctrl_sent || ctrl_axis != sent_axis || ctrl_step != sent_step ||
                   ctrl_btn != sent_btn || estop != sent_estop || detents != sent_wheel;
    /* 急停刚按下时连发几包，避免空中丢掉这一下。平时没变化就停，只留 300 ms 心跳，
     * 否则 Mach3 会把 USB 手轮当成断开并停掉点动。 */
    if (changed && estop && estop != sent_estop) {
        estop_left = 2;
    }
    if (changed && ctrl_btn != 0 && ctrl_btn != sent_btn) {
        btn_left = 2;
    }
    bool repeat = estop_left > 0 || btn_left > 0;
    if (!changed && !repeat && (uint32_t)(now - last_ctrl_ms) < 300) {
        return;
    }
    if (estop_left > 0) {
        estop_left--;
    }
    if (btn_left > 0) {
        btn_left--;
    }
    uint8_t pkt[10] = {
        0xA5,
        0x5A,
        2,
        link_seq++,
        ctrl_axis,
        ctrl_step,
        ctrl_btn,
        (uint8_t)detents,
        (uint8_t)(detents >> 8),
        estop,
    };
    uint8_t mac[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
    tx_axis = ctrl_axis;
    tx_step = ctrl_step;
    tx_btn = ctrl_btn;
    tx_estop = estop;
    tx_wheel = detents;
    tx_busy = 1;
    tx_started_ms = now;
    if (esp_now_send(mac, pkt, sizeof(pkt)) != ESP_OK) {
        tx_busy = 0;
        return;
    }
    /* 电台没把这一包发出去就不记成已发送，下一圈再发。 */
    last_ctrl_ms = now;
}

static void link_start(void)
{
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "nvs %s", esp_err_to_name(err));
        return;
    }
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_sta();
    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));
    ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_start());
    ESP_ERROR_CHECK(esp_wifi_set_channel(LINK_CHANNEL, WIFI_SECOND_CHAN_NONE));
    ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE));
    ESP_ERROR_CHECK(esp_now_init());
    ESP_ERROR_CHECK(esp_now_register_recv_cb(link_recv));
    ESP_ERROR_CHECK(esp_now_register_send_cb(link_tx_done));
    esp_now_peer_info_t peer = {0};
    memset(peer.peer_addr, 0xFF, 6);
    peer.channel = LINK_CHANNEL;
    peer.ifidx = WIFI_IF_STA;
    peer.encrypt = false;
    ESP_ERROR_CHECK(esp_now_add_peer(&peer));
    link_ready = true;
    ESP_LOGI(TAG, "link channel %d", LINK_CHANNEL);
}

static rmt_channel_handle_t rgb_chan;
static rmt_encoder_handle_t rgb_enc;

static void rgb_start(void)
{
    rmt_tx_channel_config_t tx_cfg = {
        .clk_src = RMT_CLK_SRC_DEFAULT,
        .gpio_num = PIN_RGB,
        .mem_block_symbols = 64,
        .resolution_hz = 10 * 1000 * 1000,
        .trans_queue_depth = 4,
    };
    ESP_ERROR_CHECK(rmt_new_tx_channel(&tx_cfg, &rgb_chan));
    rmt_bytes_encoder_config_t enc = {
        .bit0 = {.level0 = 1, .duration0 = 4, .level1 = 0, .duration1 = 8},
        .bit1 = {.level0 = 1, .duration0 = 8, .level1 = 0, .duration1 = 4},
        .flags.msb_first = 1,
    };
    ESP_ERROR_CHECK(rmt_new_bytes_encoder(&enc, &rgb_enc));
    ESP_ERROR_CHECK(rmt_enable(rgb_chan));
}

static void rgb_set(uint8_t r, uint8_t g, uint8_t b)
{
    uint8_t grb[3] = {g, r, b};
    rmt_transmit_config_t tx = {0};
    /* 上一帧还没发完就跳过，避免状态灯把急停和拨轮挡住。 */
    if (rmt_tx_wait_all_done(rgb_chan, 0) != ESP_OK) {
        return;
    }
    rmt_transmit(rgb_chan, rgb_enc, grb, sizeof(grb), &tx);
}

static void rgb_show(bool up, bool mach3, bool blink_on)
{
    if (!up) {
        rgb_set(blink_on ? 48 : 0, 0, 0);
    } else if (!mach3) {
        rgb_set(48, 28, 0);
    } else {
        rgb_set(0, 48, 0);
    }
}

static void status_bar(bool up)
{
    uint16_t bg = up ? 0x07E0 : 0xF800;
    uint16_t fg = up ? 0x0000 : 0xFFFF;
    draw_band(0, 20, up ? "LINK OK" : "NO LINK", 7, 24, 16, fg, bg, true);
}

/* 成品模块拨码全部打到 ON 时，PCF8574 是 0x27，PCF8574A 是 0x3F。按下为低。 */
#define NAV_UP    0x01
#define NAV_DOWN  0x02
#define NAV_LEFT  0x04
#define NAV_RIGHT 0x08
#define NAV_OK    0x10

static const struct {
    uint8_t code;
    const char *name;
} nav_menu[] = {
    {0x06, "ZERO X"},
    {0x07, "ZERO Y"},
    {0x09, "ZERO Z"},
    {0x0D, "FLOAT"},
    {0x10, "BASE"},
    {0x0B, "SPINDLE"},
    {0x08, "HOME"},
    {0x00, "CENTER"},
};

static bool menu_open;
static int menu_i;
static i2c_master_bus_handle_t i2c_bus;
static i2c_master_dev_handle_t pcf_dev;
static bool pcf_ok;
static uint8_t pulse_code;
static const char *pulse_name = "----";
static uint32_t pulse_until;

static bool pcf_attach(uint8_t addr)
{
    i2c_device_config_t dev = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = addr,
        .scl_speed_hz = 100000,
    };
    if (i2c_master_bus_add_device(i2c_bus, &dev, &pcf_dev) != ESP_OK) {
        return false;
    }
    uint8_t ones = 0xFF;
    /* 系统节拍是 100 Hz，短于 10 ms 的超时会被算成 0，驱动立刻放弃。 */
    esp_err_t err = i2c_master_transmit(pcf_dev, &ones, 1, 20);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "PCF8574 0x%02X write %s", addr, esp_err_to_name(err));
        i2c_master_bus_rm_device(pcf_dev);
        pcf_dev = NULL;
        return false;
    }
    pcf_ok = true;
    ESP_LOGI(TAG, "PCF8574 at 0x%02X", addr);
    return true;
}

static void pcf_start(void)
{
    i2c_master_bus_config_t bus = {
        .i2c_port = I2C_NUM_0,
        .sda_io_num = PIN_I2C_SDA,
        .scl_io_num = PIN_I2C_SCL,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    if (i2c_new_master_bus(&bus, &i2c_bus) != ESP_OK) {
        ESP_LOGW(TAG, "I2C bus not started");
        return;
    }
}

static void pcf_try(void)
{
    /* 一次只探一个地址，避免把急停和拨轮卡住。0x27 / 0x3F 是拨码全 ON。 */
    static const uint8_t addrs[] = {0x27, 0x3F, 0x20, 0x38};
    static uint8_t which;
    if (i2c_bus == NULL || pcf_ok) {
        return;
    }
    uint8_t addr = addrs[which];
    which = (uint8_t)((which + 1) % (sizeof(addrs) / sizeof(addrs[0])));
    if (i2c_master_probe(i2c_bus, addr, 20) == ESP_OK) {
        pcf_attach(addr);
    }
}

static void poll_nav(void)
{
    static uint32_t poll_ms;
    static uint32_t try_ms;
    static uint8_t stable = 0xFF;
    static uint8_t pending = 0xFF;
    static uint32_t pending_ms;
    static uint32_t ok_ms;
    static bool ok_long;
    uint32_t now = now_ms();

    if (pulse_code != 0 && (int32_t)(pulse_until - now) <= 0) {
        pulse_code = 0;
    }
    if (ctrl_btn == 0 && pulse_code != 0) {
        ctrl_btn = pulse_code;
        ctrl_btn_name = pulse_name;
    }

    if (!pcf_ok) {
        if ((uint32_t)(now - try_ms) < 1000) {
            return;
        }
        try_ms = now;
        pcf_try();
        return;
    }
    if ((uint32_t)(now - poll_ms) < 10) {
        return;
    }
    poll_ms = now;

    uint8_t ones = 0xFF;
    uint8_t raw = 0xFF;
    static uint8_t fail;
    if (i2c_master_transmit(pcf_dev, &ones, 1, 20) != ESP_OK ||
        i2c_master_receive(pcf_dev, &raw, 1, 20) != ESP_OK) {
        /* 连续失败就丢掉这颗芯片，下次重新探测。不能把 OK 按住的状态留在菜单里。 */
        if (++fail >= 5) {
            fail = 0;
            pcf_ok = false;
            stable = 0xFF;
            pending = 0xFF;
            i2c_master_bus_rm_device(pcf_dev);
            pcf_dev = NULL;
        }
        return;
    }
    fail = 0;
    raw |= 0xE0;
    if (raw != pending) {
        pending = raw;
        pending_ms = now;
    }
    if (raw == stable || (uint32_t)(now - pending_ms) < 20) {
        if ((stable & NAV_OK) == 0 && !ok_long && (uint32_t)(now - ok_ms) >= 600) {
            menu_open = !menu_open;
            ok_long = true;
        }
        return;
    }

    uint8_t was_down = (uint8_t)(~stable);
    uint8_t now_down = (uint8_t)(~raw);
    uint8_t just = (uint8_t)(now_down & ~was_down);
    stable = raw;

    if (menu_open && (now_down & NAV_OK) == 0) {
        int n = (int)(sizeof(nav_menu) / sizeof(nav_menu[0]));
        if (just & (NAV_UP | NAV_LEFT)) {
            menu_i = (menu_i + n - 1) % n;
        } else if (just & (NAV_DOWN | NAV_RIGHT)) {
            menu_i = (menu_i + 1) % n;
        }
    }
    if (just & NAV_OK) {
        ok_ms = now;
        ok_long = false;
    }
    if ((was_down & NAV_OK) != 0 && (now_down & NAV_OK) == 0 && !ok_long) {
        if (menu_open && nav_menu[menu_i].code != 0 && ctrl_btn == 0) {
            pulse_code = nav_menu[menu_i].code;
            pulse_name = nav_menu[menu_i].name;
            pulse_until = now + 80;
            ctrl_btn = pulse_code;
            ctrl_btn_name = pulse_name;
        }
    }
}

static void service_fast(void)
{
    read_controls();
    poll_nav();
    link_send_controls();
}

static void fmt_coord(char *dst, size_t n, char axis, float v)
{
    int len = snprintf(dst, n, "%c%+14.4f", axis, v);
    if (len < 0 || len > 15) {
        snprintf(dst, n, "%c%+14.0f", axis, v);
    }
}

void app_main(void)
{
    ESP_LOGI(TAG, "手轮板启动，点亮背光并初始化 ST7789");
    inputs_start();
    pcf_start();
    lcd_start();
    rgb_start();
    link_start();
    ESP_LOGI(TAG, "屏幕已初始化 %dx%d", LCD_W, LCD_H);

    char prev[11][24];
    memset(prev, 0, sizeof(prev));
    int shown_link = -1;
    uint32_t ticks = 0;
    uint32_t draw_ms = 0;
    uint32_t log_ms = 0;
    uint32_t reset_seen_ms = 0;
    uint16_t prev_bg[11];

    while (1) {
        service_fast();
        ticks++;

        link_pkt_t pkt;
        bool got = false;
        taskENTER_CRITICAL(&link_mux);
        if (link_rx_new) {
            pkt = link_rx;
            link_rx_new = false;
            got = true;
        }
        taskEXIT_CRITICAL(&link_mux);
        if (got) {
            link_packets++;
            link_last_ms = now_ms();
            mach3_ok = pkt.has_coord != 0;
            /* 显示包状态字节 bit6 是 Mach3 的复位灯 OEM 800，亮时屏幕上的 Reset 在闪。 */
            if (mach3_ok && (pkt.flags & 0x40) != 0) {
                reset_seen_ms = now_ms();
            }
            if (mach3_ok) {
                coord_x = pkt.x / 10000.0f;
                coord_y = pkt.y / 10000.0f;
                coord_z = pkt.z / 10000.0f;
                coord_mx = pkt.mx / 10000.0f;
                coord_my = pkt.my / 10000.0f;
                coord_mz = pkt.mz / 10000.0f;
                feed = pkt.feed;
                spindle = pkt.spindle;
            }
        }
        uint32_t now = now_ms();
        bool link_up = link_packets > 0 && (now - link_last_ms) < 1000;
        bool estop = gpio_get_level(PIN_ESTOP) != 0;
        bool mach3_reset = reset_seen_ms != 0 && (uint32_t)(now - reset_seen_ms) < 1200;
        bool alarm = estop || mach3_reset;
        bool blink_on = ((now / 250) % 2) == 0;
        if ((ticks % 50) == 0) {
            if (shown_link != (int)link_up) {
                status_bar(link_up);
                shown_link = (int)link_up;
                memset(prev, 0, sizeof(prev));
                memset(prev_bg, 0, sizeof(prev_bg));
            }
            rgb_show(link_up, mach3_ok && !mach3_reset, blink_on);
        }

        /* 坐标大约 12 Hz 刷新。急停和复位行跟着闪烁，不跟着坐标一起等。 */
        bool draw_coords = (uint32_t)(now - draw_ms) >= 80;
        if (draw_coords) {
            draw_ms = now;
        }

        char row[11][24];
        fmt_coord(row[0], sizeof(row[0]), 'X', coord_x);
        fmt_coord(row[1], sizeof(row[1]), 'X', coord_mx);
        fmt_coord(row[2], sizeof(row[2]), 'Y', coord_y);
        fmt_coord(row[3], sizeof(row[3]), 'Y', coord_my);
        fmt_coord(row[4], sizeof(row[4]), 'Z', coord_z);
        fmt_coord(row[5], sizeof(row[5]), 'Z', coord_mz);
        snprintf(row[6], sizeof(row[6]), "F%6d S%6d", feed, spindle);
        if (menu_open) {
            int menu_n = (int)(sizeof(nav_menu) / sizeof(nav_menu[0]));
            snprintf(row[7], sizeof(row[7]), "MENU %d/%d", menu_i + 1, menu_n);
            snprintf(row[8], sizeof(row[8]), "%s", nav_menu[menu_i].name);
            if (ctrl_btn != 0 && ctrl_btn != nav_menu[menu_i].code) {
                snprintf(row[9], sizeof(row[9]), "BTN %s", ctrl_btn_name);
            } else if (ctrl_btn != 0 && ctrl_btn == nav_menu[menu_i].code) {
                snprintf(row[9], sizeof(row[9]), "SENT");
            } else if (nav_menu[menu_i].code == 0) {
                snprintf(row[9], sizeof(row[9]), "NO MACRO");
            } else {
                snprintf(row[9], sizeof(row[9]), "OK RUN");
            }
        } else {
            snprintf(row[7], sizeof(row[7]), "AXIS %s", ctrl_axis_name);
            snprintf(row[8], sizeof(row[8]), "STEP %s", ctrl_step_name);
            snprintf(row[9], sizeof(row[9]), "BTN %s", ctrl_btn_name);
        }
        snprintf(row[10], sizeof(row[10]), "%s", estop ? "ESTOP" : (mach3_reset ? "RESET" : "ESTOP OK"));

        const uint16_t color[11] = {
            0x07E0, 0xF800, 0x07E0, 0xF800, 0x07E0, 0xF800,
            0xFFFF,
            menu_open ? 0xFFE0 : 0x07FF, menu_open ? 0xFFE0 : 0x07FF,
            ctrl_btn ? 0xFFE0 : 0xFFFF,
            alarm ? 0xFFFF : 0x07E0,
        };
        uint16_t bg[11];
        for (int i = 0; i < 11; i++) {
            bg[i] = 0x0000;
        }
        if (alarm && blink_on) {
            bg[10] = 0xF800;
        }
        /* 20 + (28+18)*3 + 32*4 + 34 = 320. 工件绿、大字；机械红、小一号。 */
        static const int band_y[11] = {20, 48, 66, 94, 112, 140, 158, 190, 222, 254, 286};
        static const int band_h[11] = {28, 18, 28, 18, 28, 18, 32, 32, 32, 32, 34};
        static const int band_cols[11] = {15, 15, 15, 15, 15, 15, 15, 10, 10, 10, 10};
        static const int band_cw[11] = {16, 16, 16, 16, 16, 16, 16, 24, 24, 24, 24};
        static const int band_ch[11] = {24, 16, 24, 16, 24, 16, 16, 24, 24, 24, 24};
        static const bool band_center[11] = {
            false, false, false, false, false, false, false, true, true, true, true,
        };
        static uint16_t prev_fg[11];
        for (int i = 0; i < 11; i++) {
            if (i < 7 && !draw_coords) {
                continue;
            }
            if (strcmp(prev[i], row[i]) != 0 || prev_fg[i] != color[i] || prev_bg[i] != bg[i]) {
                draw_band(band_y[i], band_h[i], row[i], band_cols[i], band_cw[i], band_ch[i],
                          color[i], bg[i], band_center[i]);
                snprintf(prev[i], sizeof(prev[i]), "%s", row[i]);
                prev_fg[i] = color[i];
                prev_bg[i] = bg[i];
            }
        }

        if ((uint32_t)(now - log_ms) >= 1000) {
            log_ms = now;
            ESP_LOGI(TAG, "%s pkts %lu rssi %d mach3 %s reset %s  X %.4f Y %.4f Z %.4f  A %d B %d enc %ld",
                     link_up ? "LINK OK" : "NO LINK", (unsigned long)link_packets, link_rssi,
                     mach3_ok ? "YES" : "NO", mach3_reset ? "FLASH" : "OFF",
                     coord_x, coord_y, coord_z,
                     gpio_get_level(PIN_ENC_A), gpio_get_level(PIN_ENC_B), (long)encoder);
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}
