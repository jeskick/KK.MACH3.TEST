/*
 * Mach3 通信测试。原生 USB 模拟 XHC WHB04B-6（10CE:EB93）。
 * 日志走 UART0（GPIO43/44，板上 UART/COM 口），115200。
 * 原生 USB 口留给 Mach3。轴、倍率、拨轮和按键由手轮板发来。
 *
 *   idf.py set-target esp32s3
 *   idf.py -p COMx flash monitor
 */

#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "class/hid/hid_device.h"
#include "driver/rmt_encoder.h"
#include "driver/rmt_tx.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_now.h"
#include "esp_random.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs_flash.h"
#include "tinyusb.h"

#define USB_VID 0x10CE
#define USB_PID 0xEB93

#define AXIS_OFF 0x06
#define FEED_0_01 0x0E
#define REPORT_IN 0x04
#define REPORT_FEATURE 0x06
#define FRAME_LEN 32

static const char *TAG = "xhc";

/* Mach3 的 ShuttlePro 按集合打开设备：col01 读手轮，col02 写屏幕。
 * 屏幕数据是 HidD_SetFeature，每次 8 字节（报告号 0x06 + 7 字节）。
 * 两个顶层集合必须分开，Windows 才会给出 col01 / col02。 */
static const uint8_t hid_report_descriptor[] = {
    0x06, 0x00, 0xFF,
    0x09, 0x01,
    0xA1, 0x01,
    0x85, REPORT_IN,
    0x15, 0x00,
    0x26, 0xFF, 0x00,
    0x75, 0x08,
    0x95, 0x07,
    0x09, 0x01,
    0x81, 0x02,
    0xC0,

    0x06, 0x00, 0xFF,
    0x09, 0x02,
    0xA1, 0x01,
    0x85, REPORT_FEATURE,
    0x15, 0x00,
    0x26, 0xFF, 0x00,
    0x75, 0x08,
    0x95, 0x07,
    0x09, 0x02,
    0xB1, 0x02,
    0xC0,
};

#define TUSB_DESC_TOTAL_LEN (TUD_CONFIG_DESC_LEN + CFG_TUD_HID * TUD_HID_DESC_LEN)

static const uint8_t hid_configuration_descriptor[] = {
    TUD_CONFIG_DESCRIPTOR(1, 1, 0, TUSB_DESC_TOTAL_LEN, TUSB_DESC_CONFIG_ATT_REMOTE_WAKEUP, 100),
    TUD_HID_DESCRIPTOR(0, 4, false, sizeof(hid_report_descriptor), 0x81, 64, 4),
};

static const tusb_desc_device_t device_descriptor = {
    .bLength = sizeof(tusb_desc_device_t),
    .bDescriptorType = TUSB_DESC_DEVICE,
    .bcdUSB = 0x0200,
    .bDeviceClass = 0x00,
    .bDeviceSubClass = 0x00,
    .bDeviceProtocol = 0x00,
    .bMaxPacketSize0 = CFG_TUD_ENDPOINT0_SIZE,
    .idVendor = USB_VID,
    .idProduct = USB_PID,
    .bcdDevice = 0x0100,
    .iManufacturer = 0x01,
    .iProduct = 0x02,
    .iSerialNumber = 0x03,
    .bNumConfigurations = 0x01,
};

static const char *hid_string_descriptor[] = {
    (char[]){0x09, 0x04},
    "KTURT.LTD",
    "WHB04B-6",
    "mach3-test",
    "XHC HID",
};

static uint8_t frame[64];
static uint8_t frame_len;
/* 这些由 USB 回调写入、主循环读出，必须 volatile，否则编译器会一直用旧值。 */
static volatile uint8_t host_seed;
static uint32_t frame_count;
static uint32_t reports_sent;
static volatile float last_x, last_y, last_z;
static volatile float last_mx, last_my, last_mz;
static volatile uint16_t last_feed, last_spindle;
static volatile uint8_t last_flags;
static volatile bool have_last;
static volatile bool coord_dirty;
static volatile bool flags_dirty;

#define LINK_CHANNEL 6
#define PIN_RGB 48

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
    /* 上一帧还没发完就跳过。不能在这里等，否则急停包会被状态灯卡住。 */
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
static bool link_ready;
static uint8_t link_seq;
static volatile uint32_t wheel_packets;
static volatile uint32_t wheel_last_ms;
static uint8_t in_axis = AXIS_OFF;
static uint8_t in_step = FEED_0_01;
static uint8_t in_btn;
static uint8_t in_estop;
static int16_t wheel_last;
static int32_t wheel_left;
static bool wheel_seen;
static int8_t wheel_sign;
static uint32_t wheel_turn_ms;
static uint8_t want_reverse;
static uint8_t wheel_holdoff;
static int8_t holdoff_dir;
static uint8_t seq_seen;
static uint8_t last_seq;
static portMUX_TYPE in_mux = portMUX_INITIALIZER_UNLOCKED;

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

static uint32_t now_ms(void)
{
    return (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);
}

static void link_recv(const esp_now_recv_info_t *info, const uint8_t *data, int len)
{
    (void)info;
    if (data == NULL || len < 4) {
        return;
    }
    if (data[0] != 0xA5 || data[1] != 0x5A || data[2] != 2 || len < 9) {
        return;
    }
    int16_t wheel = (int16_t)(data[7] | (data[8] << 8));
    uint8_t estop = (len >= 10 && data[9] != 0) ? 1 : 0;
    uint8_t seq = data[3];
    taskENTER_CRITICAL(&in_mux);
    /* 旧包和重复包丢掉。晚到的旧格数会被当成反向，或者把已经停下的轴又带动。 */
    if (seq_seen) {
        uint8_t ahead = (uint8_t)(seq - last_seq);
        if (ahead == 0 || ahead >= 128) {
            taskEXIT_CRITICAL(&in_mux);
            return;
        }
    }
    seq_seen = 1;
    last_seq = seq;
    in_axis = data[4];
    in_step = data[5];
    in_btn = data[6];
    in_estop = estop;
    if (!wheel_seen) {
        wheel_last = wheel;
        wheel_seen = true;
    } else {
        int16_t step = (int16_t)(wheel - wheel_last);
        /* 手轮重启或中间丢了很多包时，格数会跳一大截。只重新对齐，不拿这一跳去点动。 */
        if (step > 40 || step < -40) {
            wheel_sign = 0;
            want_reverse = 0;
            wheel_holdoff = 0;
        } else if (step != 0) {
            int8_t dir = step > 0 ? 1 : -1;
            uint32_t t = now_ms();
            /* 反向第一格只停。旧方向后面再来的格一律丢掉，避免触点抖一下又按住点动。
             * 反向再来一格，才换成新方向。 */
            if (wheel_holdoff) {
                if (dir == holdoff_dir) {
                    wheel_holdoff = 0;
                    wheel_sign = dir;
                    want_reverse = 1;
                    wheel_turn_ms = t;
                } else {
                    wheel_sign = 0;
                    want_reverse = 0;
                    wheel_turn_ms = t;
                }
            } else if (wheel_sign != 0 && dir != wheel_sign) {
                wheel_holdoff = 1;
                holdoff_dir = dir;
                wheel_sign = 0;
                want_reverse = 0;
                wheel_turn_ms = t;
            } else {
                wheel_sign = dir;
                wheel_turn_ms = t;
            }
        }
        wheel_last = wheel;
    }
    taskEXIT_CRITICAL(&in_mux);
    wheel_packets++;
    wheel_last_ms = now_ms();
}

static bool link_send(void)
{
    if (!link_ready) {
        return false;
    }
    link_pkt_t pkt = {
        .magic0 = 0xA5,
        .magic1 = 0x5A,
        .type = 1,
        .seq = link_seq++,
        .has_coord = have_last ? 1 : 0,
        .flags = last_flags,
        .x = (int32_t)(last_x * 10000.0f),
        .y = (int32_t)(last_y * 10000.0f),
        .z = (int32_t)(last_z * 10000.0f),
        .feed = last_feed,
        .spindle = last_spindle,
        .mx = (int32_t)(last_mx * 10000.0f),
        .my = (int32_t)(last_my * 10000.0f),
        .mz = (int32_t)(last_mz * 10000.0f),
    };
    uint8_t mac[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
    return esp_now_send(mac, (const uint8_t *)&pkt, sizeof(pkt)) == ESP_OK;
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
    esp_now_peer_info_t peer = {0};
    memset(peer.peer_addr, 0xFF, 6);
    peer.channel = LINK_CHANNEL;
    peer.ifidx = WIFI_IF_STA;
    peer.encrypt = false;
    ESP_ERROR_CHECK(esp_now_add_peer(&peer));
    link_ready = true;
    ESP_LOGI(TAG, "link channel %d", LINK_CHANNEL);
}

static float coordinate(const uint8_t *p)
{
    uint16_t integer = (uint16_t)(p[0] | (p[1] << 8));
    uint16_t fraction_bits = (uint16_t)(p[2] | (p[3] << 8));
    float value = integer + (fraction_bits & 0x7FFF) / 10000.0f;
    if (fraction_bits & 0x8000) {
        value = -value;
    }
    return value;
}

static void decode_frame(const uint8_t *p)
{
    host_seed = p[2];
    /* bit6 是 Mach3 复位灯（OEM LED 800）。亮的时候屏幕上的 Reset 在闪。 */
    uint8_t flags = p[3];
    float x = coordinate(p + 4);
    float y = coordinate(p + 8);
    float z = coordinate(p + 12);
    uint16_t feed = (uint16_t)(p[16] | (p[17] << 8));
    uint16_t spindle = (uint16_t)(p[18] | (p[19] << 8));
    float mx = coordinate(p + 20);
    float my = coordinate(p + 24);
    float mz = coordinate(p + 28);
    frame_count++;

    if (flags != last_flags) {
        flags_dirty = true;
    }
    bool changed = !have_last || x != last_x || y != last_y || z != last_z ||
                   mx != last_mx || my != last_my || mz != last_mz ||
                   feed != last_feed || spindle != last_spindle;
    have_last = true;
    last_flags = flags;
    if (!changed) {
        return;
    }
    coord_dirty = true;
    last_x = x;
    last_y = y;
    last_z = z;
    last_mx = mx;
    last_my = my;
    last_mz = mz;
    last_feed = feed;
    last_spindle = spindle;

    if ((frame_count % 20) == 0) {
        ESP_LOGI(TAG, "工件 X %8.4f Y %8.4f Z %8.4f  机械 X %8.4f Y %8.4f Z %8.4f  F %u S %u flags %02X",
                 x, y, z, mx, my, mz, feed, spindle, flags);
    }
}

static void consume_host_bytes(const uint8_t *data, uint16_t len)
{
    for (uint16_t i = 0; i < len; i++) {
        if (frame_len >= sizeof(frame)) {
            memmove(frame, frame + 1, sizeof(frame) - 1);
            frame_len = sizeof(frame) - 1;
        }
        frame[frame_len++] = data[i];
    }

    while (frame_len >= FRAME_LEN) {
        int start = -1;
        for (int i = 0; i < frame_len - 1; i++) {
            if (frame[i] == 0xFE && frame[i + 1] == 0xFD) {
                start = i;
                break;
            }
        }
        if (start < 0) {
            frame[0] = frame[frame_len - 1];
            frame_len = 1;
            return;
        }
        if (start + FRAME_LEN > frame_len) {
            if (start > 0) {
                memmove(frame, frame + start, frame_len - start);
                frame_len = (uint8_t)(frame_len - start);
            }
            return;
        }
        int inner = -1;
        for (int j = start + 2; j + 1 < start + FRAME_LEN; j++) {
            if (frame[j] == 0xFE && frame[j + 1] == 0xFD) {
                inner = j;
                break;
            }
        }
        if (inner >= 0) {
            memmove(frame, frame + inner, frame_len - inner);
            frame_len = (uint8_t)(frame_len - inner);
            continue;
        }
        decode_frame(frame + start);
        uint8_t rest = (uint8_t)(frame_len - (start + FRAME_LEN));
        memmove(frame, frame + start + FRAME_LEN, rest);
        frame_len = rest;
    }
}

uint8_t const *tud_hid_descriptor_report_cb(uint8_t instance)
{
    (void)instance;
    return hid_report_descriptor;
}

uint16_t tud_hid_get_report_cb(uint8_t instance, uint8_t report_id, hid_report_type_t report_type, uint8_t *buffer, uint16_t reqlen)
{
    (void)instance;
    (void)report_id;
    (void)report_type;
    if (reqlen == 0) {
        return 0;
    }
    memset(buffer, 0, reqlen);
    return reqlen;
}

void tud_hid_set_report_cb(uint8_t instance, uint8_t report_id, hid_report_type_t report_type, uint8_t const *buffer, uint16_t bufsize)
{
    (void)instance;
    (void)report_type;
    if (buffer == NULL || bufsize == 0) {
        return;
    }
    if (report_id == 0) {
        report_id = buffer[0];
        buffer++;
        bufsize--;
    }
    if (report_id != REPORT_FEATURE) {
        ESP_LOGI(TAG, "忽略报告 id=%u len=%u", report_id, bufsize);
        return;
    }
    if (bufsize > 0 && buffer[0] == REPORT_FEATURE) {
        buffer++;
        bufsize--;
    }
    consume_host_bytes(buffer, bufsize);
}

static int8_t jog_inflight;
static uint32_t jog_ms;
static float jog_last_pos;
static uint32_t jog_stable_ms;
static bool jog_saw_move;
static uint8_t estop_phase;
static uint32_t estop_until;
static uint8_t reset_phase;
static uint32_t reset_until;
static uint32_t reset_led_ms;

/* 显示包 bit6 是复位灯。灯会闪，主循环看到一次就保持约 1.2 秒，避免闪灭的空隙被当成已经恢复。 */
static bool mach3_in_reset(void)
{
    return reset_led_ms != 0 && (uint32_t)(now_ms() - reset_led_ms) < 1200;
}

static bool axis_selected(uint8_t axis)
{
    return axis == 0x11 || axis == 0x12 || axis == 0x13;
}

static float axis_pos(uint8_t axis)
{
    if (axis == 0x11) {
        return last_mx;
    }
    if (axis == 0x12) {
        return last_my;
    }
    if (axis == 0x13) {
        return last_mz;
    }
    return 0.0f;
}

/* 手还在转就按住这一个方向，插件不会每格都停。
 * 手停下就不再补发剩下的格。反向要等当前运动停住再换向。 */
static int8_t peek_jog_step(uint8_t axis, uint8_t step, uint8_t estop)
{
    uint32_t now = now_ms();
    int8_t sign;
    uint32_t turned;
    uint8_t reverse;
    uint8_t holdoff;
    taskENTER_CRITICAL(&in_mux);
    sign = wheel_sign;
    turned = wheel_turn_ms;
    reverse = want_reverse;
    holdoff = wheel_holdoff;
    if (estop || !axis_selected(axis) || mach3_in_reset()) {
        wheel_left = 0;
        wheel_sign = 0;
        want_reverse = 0;
        wheel_holdoff = 0;
        holdoff = 0;
    }
    taskEXIT_CRITICAL(&in_mux);
    if (estop || !axis_selected(axis) || mach3_in_reset()) {
        jog_inflight = 0;
        return 0;
    }
    /* 手轮心跳是 300 ms。超过 700 ms 还没有包，链路已经断了，必须松开点动。 */
    if (wheel_packets == 0 || (uint32_t)(now - wheel_last_ms) > 700) {
        taskENTER_CRITICAL(&in_mux);
        wheel_sign = 0;
        want_reverse = 0;
        wheel_holdoff = 0;
        taskEXIT_CRITICAL(&in_mux);
        jog_inflight = 0;
        return 0;
    }
    bool turning = (uint32_t)(now - turned) < 150;
    if (holdoff) {
        taskENTER_CRITICAL(&in_mux);
        wheel_sign = 0;
        want_reverse = 0;
        if (!turning) {
            wheel_holdoff = 0;
        }
        taskEXIT_CRITICAL(&in_mux);
        jog_inflight = 0;
        return 0;
    }
    if (sign == 0 || !turning) {
        taskENTER_CRITICAL(&in_mux);
        wheel_sign = 0;
        want_reverse = 0;
        taskEXIT_CRITICAL(&in_mux);
        jog_inflight = 0;
        return 0;
    }
    if (reverse && jog_inflight != 0 && jog_inflight != sign) {
        float pos = axis_pos(axis);
        float moved = 0.002f;
        if (have_last && fabsf(pos - jog_last_pos) >= moved) {
            jog_saw_move = true;
            jog_stable_ms = now;
            jog_last_pos = pos;
        }
        bool settled = jog_saw_move && (uint32_t)(now - jog_stable_ms) >= 60;
        bool no_motion = !jog_saw_move && (uint32_t)(now - jog_ms) >= 200;
        bool too_long = (uint32_t)(now - jog_ms) >= 2000;
        if (!settled && !no_motion && !too_long) {
            return 0;
        }
        taskENTER_CRITICAL(&in_mux);
        want_reverse = 0;
        taskEXIT_CRITICAL(&in_mux);
        jog_inflight = 0;
    }
    return sign;
}

static void commit_jog_step(int8_t delta, uint8_t axis)
{
    jog_inflight = delta;
    jog_ms = now_ms();
    jog_last_pos = axis_pos(axis);
    jog_saw_move = false;
    jog_stable_ms = jog_ms;
}

static uint8_t macro_btn;
static uint8_t macro_phase;
static uint32_t macro_until;

static bool macro_oneshot(uint8_t btn)
{
    /* 清零、对刀、回零按住不能连发，否则宏会重入。 */
    return btn == 0x06 || btn == 0x07 || btn == 0x08 || btn == 0x09 || btn == 0x0A || btn == 0x0D || btn == 0x10;
}

static uint8_t pulse_macro(uint8_t btn)
{
    if (!macro_oneshot(btn)) {
        if (btn == 0) {
            macro_phase = 0;
            macro_btn = 0;
            macro_until = 0;
        }
        return btn;
    }
    if (macro_phase == 0 || macro_btn != btn) {
        macro_phase = 1;
        macro_btn = btn;
        macro_until = 0;
    }
    if (macro_phase == 1) {
        return btn;
    }
    return 0;
}

static void note_macro_sent(uint8_t reported)
{
    if (macro_phase != 1 || reported != macro_btn) {
        return;
    }
    uint32_t now = now_ms();
    if (macro_until == 0) {
        macro_until = now + 80;
    } else if ((int32_t)(macro_until - now) <= 0) {
        macro_phase = 2;
    }
}

static uint8_t pulse_reset(uint8_t btn, uint8_t estop)
{
    if (!estop) {
        estop_phase = 0;
        estop_until = 0;
    } else if (estop_phase == 0 && !mach3_in_reset()) {
        /* 软件已经在急停闪烁时，再按急停不能再送复位。复位是翻转的，再送一次会把闪烁取消。 */
        estop_phase = 1;
    }
    if (btn != 0x01) {
        reset_phase = 0;
        reset_until = 0;
    } else if (reset_phase == 0) {
        reset_phase = 1;
    }
    /* 复位只保持很短。一直按着的话，Mach3 会认为复位按钮没有松开，弹出“错误复位”。 */
    if (estop_phase == 1 || reset_phase == 1) {
        return 0x01;
    }
    if (btn == 0x01) {
        return 0;
    }
    return btn;
}

static void note_reset_sent(uint8_t reported)
{
    uint32_t now = now_ms();
    if (reported != 0x01) {
        return;
    }
    if (estop_phase == 1) {
        if (estop_until == 0) {
            estop_until = now + 80;
        } else if ((int32_t)(estop_until - now) <= 0) {
            estop_phase = 2;
        }
    }
    if (reset_phase == 1) {
        if (reset_until == 0) {
            reset_until = now + 80;
        } else if ((int32_t)(reset_until - now) <= 0) {
            reset_phase = 2;
        }
    }
}

static bool send_pendant_report(uint8_t axis, uint8_t step, uint8_t btn, int8_t delta)
{
    if (!tud_mounted() || !tud_hid_ready()) {
        return false;
    }
    uint8_t random_byte = (uint8_t)(esp_random() & 0xFF);
    /* 1 复位、2 停止、3 启动直接放在按键字节。0x10 也要放在按键字节，插件才把它当成自定义宏。
     * 其余功能插件只在修饰字节为 0x0C 时才执行。 */
    uint8_t report_key = btn;
    uint8_t report_mod = 0;
    /* 0x06/0x07/0x09/0x10 放在按键字节，插件才按自定义宏执行。 */
    if (btn >= 0x04 && btn != 0x06 && btn != 0x07 && btn != 0x09 && btn != 0x10) {
        report_key = 0x0C;
        report_mod = btn;
    }
    /* ShuttlePro 用当天日期（显示包第 3 字节）和按键字节算校验，对不上就整包丢掉。 */
    uint8_t inv = (uint8_t)~random_byte;
    uint8_t crc = (uint8_t)((inv + report_key) ^ (host_seed | inv));
    uint8_t packet[7] = {
        random_byte,
        report_key,
        report_mod,
        step,
        axis,
        (uint8_t)delta,
        crc,
    };
    if (!tud_hid_report(REPORT_IN, packet, sizeof(packet))) {
        return false;
    }
    reports_sent++;
    return true;
}

void app_main(void)
{
    const tinyusb_config_t tusb_cfg = {
        .device_descriptor = &device_descriptor,
        .string_descriptor = hid_string_descriptor,
        .string_descriptor_count = sizeof(hid_string_descriptor) / sizeof(hid_string_descriptor[0]),
        .external_phy = false,
#if (TUD_OPT_HIGH_SPEED)
        .fs_configuration_descriptor = hid_configuration_descriptor,
        .hs_configuration_descriptor = hid_configuration_descriptor,
        .qualifier_descriptor = NULL,
#else
        .configuration_descriptor = hid_configuration_descriptor,
#endif
    };
    ESP_ERROR_CHECK(tinyusb_driver_install(&tusb_cfg));
    rgb_start();
    link_start();
    ESP_LOGI(TAG, "USB %04X:%04X 已启动，等待 Mach3 回传坐标", USB_VID, USB_PID);

    TickType_t last_wait_log = xTaskGetTickCount();
    uint32_t loops = 0;
    uint32_t hid_ms = 0;
    uint32_t disp_ms = 0;
    uint8_t hid_axis = 0xFF;
    uint8_t hid_step = 0xFF;
    uint8_t hid_btn = 0xFF;
    uint8_t hid_estop = 0xFF;

    while (1) {
        uint32_t now = now_ms();
        uint8_t axis;
        uint8_t step;
        uint8_t btn;
        uint8_t estop;
        taskENTER_CRITICAL(&in_mux);
        axis = in_axis;
        step = in_step;
        btn = in_btn;
        estop = in_estop;
        taskEXIT_CRITICAL(&in_mux);
        if (have_last && (last_flags & 0x40) != 0) {
            reset_led_ms = now;
        }
        uint8_t eff_btn = pulse_macro(pulse_reset(btn, estop));
        int8_t delta = peek_jog_step(axis, step, estop);
        bool reset_release = (estop_phase == 1 && estop_until != 0 && (int32_t)(estop_until - now) <= 0) ||
                             (reset_phase == 1 && reset_until != 0 && (int32_t)(reset_until - now) <= 0) ||
                             (macro_phase == 1 && macro_until != 0 && (int32_t)(macro_until - now) <= 0);
        static int8_t hid_delta;
        static uint32_t stop_until;
        static uint8_t stop_axis;
        static uint8_t stop_step;
        /* 插件要连续约 100 ms 看不到拨轮增量才松开点动。换轴、换速度、反向之前，
         * 先用正在走的那一轴把增量送 0，并保持 130 ms，避免旧轴停不下来。 */
        bool axis_changed = hid_axis != 0xFF && axis != hid_axis;
        bool step_changed = hid_step != 0xFF && step != hid_step;
        if (hid_delta != 0 && (delta == 0 || delta != hid_delta || axis_changed || step_changed)) {
            stop_until = now + 130;
            stop_axis = hid_axis;
            stop_step = hid_step;
        }
        bool stopping = stop_until != 0 && (int32_t)(stop_until - now) > 0;
        uint8_t send_axis = axis;
        uint8_t send_step = step;
        int8_t send_delta = delta;
        if (stopping) {
            send_axis = stop_axis;
            send_step = stop_step;
            send_delta = 0;
        } else {
            stop_until = 0;
        }
        /* 同一个方向每 50 ms 续一次，手轮不停机床就连续走。停下后这 130 ms 里反复送 0。 */
        bool jog_refresh = send_delta != 0 && (hid_delta != send_delta || (uint32_t)(now - jog_ms) >= 50);
        bool jog_release = send_delta == 0 && (hid_delta != 0 || (stopping && (uint32_t)(now - hid_ms) >= 50));
        bool hid_due = send_axis != hid_axis || send_step != hid_step || eff_btn != hid_btn || estop != hid_estop ||
                       jog_refresh || jog_release || reset_release || (uint32_t)(now - hid_ms) >= 300;
        if (hid_due && send_pendant_report(send_axis, send_step, eff_btn, send_delta)) {
            hid_delta = send_delta;
            if (send_delta != 0) {
                commit_jog_step(send_delta, send_axis);
            }
            note_reset_sent(eff_btn);
            note_macro_sent(eff_btn);
            hid_axis = send_axis;
            hid_step = send_step;
            hid_btn = eff_btn;
            hid_estop = estop;
            hid_ms = now;
        }

        bool disp_due = flags_dirty || (coord_dirty && (uint32_t)(now - disp_ms) >= 80) ||
                        (have_last && (uint32_t)(now - disp_ms) >= 400);
        if (disp_due && link_send()) {
            flags_dirty = false;
            coord_dirty = false;
            disp_ms = now;
        }

        loops++;
        if ((loops % 50) == 0) {
            bool wheel_up = wheel_packets > 0 && (now_ms() - wheel_last_ms) < 1000;
            rgb_show(wheel_up, have_last, ((loops / 25) % 2) == 0);
        }
        if ((loops % 500) == 0) {
            bool wheel_up = wheel_packets > 0 && (now_ms() - wheel_last_ms) < 1000;
            ESP_LOGI(TAG, "%s pkts %lu hid %lu", wheel_up ? "WHEEL LINK OK" : "WHEEL NO LINK",
                     (unsigned long)wheel_packets, (unsigned long)reports_sent);
        }

        if (frame_count == 0 && (xTaskGetTickCount() - last_wait_log) > pdMS_TO_TICKS(2000)) {
            last_wait_log = xTaskGetTickCount();
            ESP_LOGI(TAG, "仍未收到显示数据。已发送 %lu 帧。确认 XHC 插件已启用并重启过 Mach3",
                     (unsigned long)reports_sent);
        }
        vTaskDelay(pdMS_TO_TICKS(2));
    }
}
