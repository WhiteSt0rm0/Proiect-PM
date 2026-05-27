#include <stdio.h>
#include <string.h>
#include <stdbool.h>
#include <unistd.h>
#include <errno.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "driver/rmt_tx.h"
#include "driver/rmt_encoder.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_rom_sys.h"
#include "esp_mac.h"

#include "esp_lcd_panel_io.h"
#include "esp_lcd_panel_vendor.h"
#include "esp_lcd_panel_ops.h"

// --- INCLUDES PENTRU WI-FI SI UDP ---
#include "esp_wifi.h"
#include "esp_netif.h"
#include "nvs_flash.h"
#include "lwip/sockets.h"
#include "lwip/inet.h"

static const char *TAG = "SMART_FAN_FINAL";

// --- PINI T-HMI ---
#define PWM_PIN         16
#define TACHO_PIN       15
#define DHT_PIN         17
#define ARGB_PIN        18

#define LCD_DATA0_PIN 48
#define LCD_DATA1_PIN 47
#define LCD_DATA2_PIN 39
#define LCD_DATA3_PIN 40
#define LCD_DATA4_PIN 41
#define LCD_DATA5_PIN 42
#define LCD_DATA6_PIN 45
#define LCD_DATA7_PIN 46
#define LCD_PCLK_PIN  8
#define LCD_CS_PIN    6
#define LCD_DC_PIN    7
#define LCD_RST_PIN   -1

// --- ARGB CONFIG ---
#define NUM_LEDS        16
#define NUM_ARGB_MODES  5

volatile float global_temp = 20.0;
volatile uint32_t global_rpm = 0;
volatile uint32_t pulse_count = 0;
volatile uint64_t last_pulse_time = 0;

// --- VARIABILE GLOBALE PENTRU MODUL MANUAL ---
volatile bool is_manual_mode = false;
volatile uint32_t manual_duty = 128;

// --- VARIABILE GLOBALE ARGB ---
volatile uint8_t argb_mode = 0;

esp_lcd_panel_handle_t panel_handle = NULL;
static uint16_t framebuffer[320 * 240];

// Font minimalist
static const uint8_t font8x8[128][8] = {
    [' '] = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00},
    ['.'] = {0x00, 0x00, 0x00, 0x00, 0x00, 0x60, 0x60, 0x00},
    [':'] = {0x00, 0x00, 0x18, 0x18, 0x00, 0x18, 0x18, 0x00},
    ['0'] = {0x3c, 0x66, 0x6e, 0x76, 0x66, 0x66, 0x3c, 0x00},
    ['1'] = {0x18, 0x38, 0x18, 0x18, 0x18, 0x18, 0x7e, 0x00},
    ['2'] = {0x3c, 0x66, 0x06, 0x0c, 0x30, 0x60, 0x7e, 0x00},
    ['3'] = {0x3c, 0x66, 0x06, 0x1c, 0x06, 0x66, 0x3c, 0x00},
    ['4'] = {0x06, 0x0e, 0x1e, 0x66, 0x7f, 0x06, 0x06, 0x00},
    ['5'] = {0x7e, 0x60, 0x7c, 0x06, 0x06, 0x66, 0x3c, 0x00},
    ['6'] = {0x3c, 0x60, 0x7c, 0x66, 0x66, 0x66, 0x3c, 0x00},
    ['7'] = {0x7e, 0x06, 0x0c, 0x18, 0x30, 0x30, 0x30, 0x00},
    ['8'] = {0x3c, 0x66, 0x66, 0x3c, 0x66, 0x66, 0x3c, 0x00},
    ['9'] = {0x3c, 0x66, 0x66, 0x3e, 0x06, 0x06, 0x3c, 0x00},
    ['A'] = {0x18, 0x24, 0x24, 0x3c, 0x24, 0x24, 0x24, 0x00},
    ['L'] = {0x40, 0x40, 0x40, 0x40, 0x40, 0x40, 0x7e, 0x00},
    ['N'] = {0x42, 0x62, 0x52, 0x4a, 0x46, 0x42, 0x42, 0x00},
    ['O'] = {0x3c, 0x42, 0x42, 0x42, 0x42, 0x42, 0x3c, 0x00},
    ['U'] = {0x42, 0x42, 0x42, 0x42, 0x42, 0x42, 0x3c, 0x00},
    ['T'] = {0x7e, 0x18, 0x18, 0x18, 0x18, 0x18, 0x18, 0x00},
    ['e'] = {0x00, 0x00, 0x3c, 0x66, 0x7e, 0x60, 0x3c, 0x00},
    ['m'] = {0x00, 0x00, 0x6c, 0x92, 0x92, 0x92, 0x92, 0x00},
    ['p'] = {0x00, 0x00, 0x7c, 0x66, 0x66, 0x7c, 0x60, 0x60},
    ['R'] = {0x7c, 0x66, 0x66, 0x7c, 0x78, 0x6c, 0x66, 0x00},
    ['P'] = {0x7c, 0x66, 0x66, 0x7c, 0x60, 0x60, 0x60, 0x00},
    ['M'] = {0x66, 0x77, 0x7f, 0x6b, 0x66, 0x66, 0x66, 0x00},
    ['C'] = {0x3c, 0x66, 0x60, 0x60, 0x60, 0x66, 0x3c, 0x00},
    ['I'] = {0x3c, 0x18, 0x18, 0x18, 0x18, 0x18, 0x3c, 0x00},
    ['D'] = {0x78, 0x66, 0x66, 0x66, 0x66, 0x66, 0x78, 0x00},
    ['E'] = {0x7e, 0x60, 0x60, 0x7c, 0x60, 0x60, 0x7e, 0x00},
    ['B'] = {0x7c, 0x66, 0x66, 0x7c, 0x66, 0x66, 0x7c, 0x00},
    ['G'] = {0x3c, 0x60, 0x60, 0x6e, 0x66, 0x66, 0x3c, 0x00},
    ['H'] = {0x66, 0x66, 0x66, 0x7e, 0x66, 0x66, 0x66, 0x00},
    ['W'] = {0x42, 0x42, 0x42, 0x5a, 0x5a, 0x66, 0x42, 0x00},
    ['F'] = {0x7e, 0x60, 0x60, 0x7c, 0x60, 0x60, 0x60, 0x00},
    ['S'] = {0x3c, 0x60, 0x60, 0x3c, 0x06, 0x06, 0x3c, 0x00},
    ['V'] = {0x66, 0x66, 0x66, 0x66, 0x66, 0x3c, 0x18, 0x00},
    ['K'] = {0x66, 0x6c, 0x78, 0x70, 0x78, 0x6c, 0x66, 0x00},
    ['Y'] = {0x66, 0x66, 0x3c, 0x18, 0x18, 0x18, 0x18, 0x00},
    ['X'] = {0x66, 0x66, 0x3c, 0x18, 0x3c, 0x66, 0x66, 0x00},
    ['J'] = {0x06, 0x06, 0x06, 0x06, 0x66, 0x66, 0x3c, 0x00},
    ['Z'] = {0x7e, 0x06, 0x0c, 0x18, 0x30, 0x60, 0x7e, 0x00},
    ['Q'] = {0x3c, 0x66, 0x66, 0x6e, 0x66, 0x66, 0x3c, 0x00},
    ['-'] = {0x00, 0x00, 0x00, 0x7e, 0x00, 0x00, 0x00, 0x00}
};

static void clear_framebuffer(uint16_t color) {
    for (int i = 0; i < 320 * 240; i++) framebuffer[i] = color;
}

static void draw_char_to_fb(int x_start, int y_start, char c, uint16_t color) {
    if ((uint8_t)c >= 128) c = ' ';
    int scale = 3;
    for (int y = 0; y < 8; y++) {
        uint8_t row = font8x8[(uint8_t)c][y];
        for (int x = 0; x < 8; x++) {
            if (row & (0x80 >> x)) {
                for (int sy = 0; sy < scale; sy++) {
                    for (int sx = 0; sx < scale; sx++) {
                        int px = x_start + x * scale + sx;
                        int py = y_start + y * scale + sy;
                        if (px >= 0 && px < 320 && py >= 0 && py < 240) {
                            framebuffer[py * 320 + px] = color;
                        }
                    }
                }
            }
        }
    }
}

static void draw_string_to_fb(int x, int y, const char *str, uint16_t color) {
    while (*str) {
        draw_char_to_fb(x, y, *str, color);
        x += 24;
        str++;
    }
}

// --- FUNCTII DHT22 ---
static int dht_wait_state(int state, int timeout_us) {
    uint64_t start = esp_timer_get_time();
    while (gpio_get_level(DHT_PIN) == state) {
        if ((esp_timer_get_time() - start) > timeout_us) return -1;
    }
    return (int)(esp_timer_get_time() - start);
}

static bool read_dht22(float *temp) {
    uint8_t data[5] = {0};
    gpio_set_direction(DHT_PIN, GPIO_MODE_OUTPUT);
    gpio_set_level(DHT_PIN, 0);
    esp_rom_delay_us(3000);
    gpio_set_direction(DHT_PIN, GPIO_MODE_INPUT);
    taskDISABLE_INTERRUPTS();
    if (dht_wait_state(1, 100) == -1) { taskENABLE_INTERRUPTS(); return false; }
    if (dht_wait_state(0, 100) == -1) { taskENABLE_INTERRUPTS(); return false; }
    if (dht_wait_state(1, 100) == -1) { taskENABLE_INTERRUPTS(); return false; }
    for (int i = 0; i < 40; i++) {
        if (dht_wait_state(0, 100) == -1) { taskENABLE_INTERRUPTS(); return false; }
        int duration = dht_wait_state(1, 100);
        if (duration == -1) { taskENABLE_INTERRUPTS(); return false; }
        data[i / 8] <<= 1;
        if (duration > 40) data[i / 8] |= 1;
    }
    taskENABLE_INTERRUPTS();
    if (data[0] == 0 && data[1] == 0 && data[2] == 0 && data[3] == 0) return false;
    if (data[4] != ((data[0] + data[1] + data[2] + data[3]) & 0xFF)) return false;
    int16_t t = (data[2] << 8) | data[3];
    if (t & 0x8000) *temp = -(t & 0x7FFF) / 10.0;
    else *temp = t / 10.0;
    return true;
}

// --- FUNCTII VENTILATOR ---
static void IRAM_ATTR tacho_isr_handler(void* arg) {
    uint64_t now = esp_timer_get_time();
    if ((now - last_pulse_time) > 2500) {
        pulse_count++;
        last_pulse_time = now;
    }
}

static void fan_hardware_init(void) {
    ledc_timer_config_t ledc_timer = {
        .speed_mode = LEDC_LOW_SPEED_MODE, .timer_num = LEDC_TIMER_0,
        .duty_resolution = LEDC_TIMER_8_BIT, .freq_hz = 25000, .clk_cfg = LEDC_AUTO_CLK
    };
    ledc_timer_config(&ledc_timer);
    ledc_channel_config_t ledc_channel = {
        .speed_mode = LEDC_LOW_SPEED_MODE, .channel = LEDC_CHANNEL_0,
        .timer_sel = LEDC_TIMER_0, .intr_type = LEDC_INTR_DISABLE,
        .gpio_num = PWM_PIN, .duty = 0, .hpoint = 0
    };
    ledc_channel_config(&ledc_channel);
    gpio_config_t io_conf = {
        .intr_type = GPIO_INTR_NEGEDGE, .pin_bit_mask = (1ULL << TACHO_PIN),
        .mode = GPIO_MODE_INPUT, .pull_up_en = 1, .pull_down_en = 0
    };
    gpio_config(&io_conf);
    gpio_install_isr_service(0);
    gpio_isr_handler_add(TACHO_PIN, tacho_isr_handler, (void*) TACHO_PIN);
}

// --- INITIALIZARE ECRAN ---
static void init_display_primitive(void) {
    esp_lcd_i80_bus_handle_t i80_bus = NULL;
    esp_lcd_i80_bus_config_t bus_config = {
        .clk_src = LCD_CLK_SRC_DEFAULT, .dc_gpio_num = LCD_DC_PIN, .wr_gpio_num = LCD_PCLK_PIN,
        .data_gpio_nums = { LCD_DATA0_PIN, LCD_DATA1_PIN, LCD_DATA2_PIN, LCD_DATA3_PIN,
                            LCD_DATA4_PIN, LCD_DATA5_PIN, LCD_DATA6_PIN, LCD_DATA7_PIN },
        .bus_width = 8, .max_transfer_bytes = 320 * 240 * 2
    };
    ESP_ERROR_CHECK(esp_lcd_new_i80_bus(&bus_config, &i80_bus));
    esp_lcd_panel_io_handle_t io_handle = NULL;
    esp_lcd_panel_io_i80_config_t io_config = {
        .cs_gpio_num = LCD_CS_PIN, .pclk_hz = 4 * 1000 * 1000, .trans_queue_depth = 1,
        .dc_levels = { .dc_data_level = 1 }, .lcd_cmd_bits = 8, .lcd_param_bits = 8,
    };
    ESP_ERROR_CHECK(esp_lcd_new_panel_io_i80(i80_bus, &io_config, &io_handle));
    esp_lcd_panel_dev_config_t panel_config = {
        .reset_gpio_num = LCD_RST_PIN, .rgb_ele_order = LCD_RGB_ELEMENT_ORDER_RGB, .bits_per_pixel = 16,
    };
    ESP_ERROR_CHECK(esp_lcd_new_panel_st7789(io_handle, &panel_config, &panel_handle));
    esp_lcd_panel_reset(panel_handle);
    esp_lcd_panel_init(panel_handle);
    esp_lcd_panel_invert_color(panel_handle, false);
    esp_lcd_panel_swap_xy(panel_handle, true);
    esp_lcd_panel_mirror(panel_handle, false, true);
    esp_lcd_panel_disp_on_off(panel_handle, true);
}

static void log_wifi_sta_mac(void) {
    uint8_t mac[6] = {0};
    if (esp_read_mac(mac, ESP_MAC_WIFI_STA) == ESP_OK) {
        ESP_LOGI(TAG, "Wi-Fi STA MAC: %02X:%02X:%02X:%02X:%02X:%02X",
                 mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
    } else {
        ESP_LOGW(TAG, "Failed to read Wi-Fi STA MAC");
    }
}

// --- FUNCTII WI-FI SI UDP ---
static void wifi_init_softap(void) {
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_ap();
    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));
    wifi_config_t wifi_config = {
        .ap = {
            .ssid = "FanController",
            .ssid_len = strlen("FanController"),
            .channel = 1,
            .password = "",
            .max_connection = 4,
            .authmode = WIFI_AUTH_OPEN
        },
    };
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_AP));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &wifi_config));
    ESP_ERROR_CHECK(esp_wifi_start());
    ESP_LOGI(TAG, "Wi-Fi AP pornit. SSID: %s, IP: 192.168.4.1", wifi_config.ap.ssid);
}

static void parse_command(const char *cmd) {
    ESP_LOGI(TAG, "Comanda primita: %s", cmd);
    if (strcmp(cmd, "MODE_AUTO") == 0) {
        is_manual_mode = false;
        ESP_LOGI(TAG, "Sistem comutat pe MOD AUTO");
    } else if (strcmp(cmd, "MODE_MANUAL") == 0) {
        is_manual_mode = true;
        manual_duty = 128;
        ESP_LOGI(TAG, "Sistem comutat pe MOD MANUAL (50%%)");
    } else if (strcmp(cmd, "SPEED_UP") == 0) {
        if (manual_duty <= 242) manual_duty += 13;
        else manual_duty = 255;
        ESP_LOGI(TAG, "Viteza crescuta. Duty: %lu", manual_duty);
    } else if (strcmp(cmd, "SPEED_DOWN") == 0) {
        if (manual_duty >= 13) manual_duty -= 13;
        else manual_duty = 0;
        ESP_LOGI(TAG, "Viteza scazuta. Duty: %lu", manual_duty);
    } else if (strcmp(cmd, "TOGGLE_ARGB") == 0) {
        argb_mode = (argb_mode + 1) % NUM_ARGB_MODES;
        ESP_LOGI(TAG, "ARGB Mode schimbat: %u", argb_mode);
    }
}

static void udp_server_task(void *pvParameters) {
    char rx_buffer[128];
    struct sockaddr_in dest_addr;
    dest_addr.sin_addr.s_addr = htonl(INADDR_ANY);
    dest_addr.sin_family = AF_INET;
    dest_addr.sin_port = htons(4210);
    int sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (sock < 0) {
        ESP_LOGE(TAG, "Eroare la crearea socketului: errno %d", errno);
        vTaskDelete(NULL);
        return;
    }
    ESP_LOGI(TAG, "Socket UDP creat");
    int err = bind(sock, (struct sockaddr *)&dest_addr, sizeof(dest_addr));
    if (err < 0) {
        ESP_LOGE(TAG, "Eroare la bind: errno %d", errno);
        close(sock);
        vTaskDelete(NULL);
        return;
    }
    ESP_LOGI(TAG, "Socket UDP legat pe portul 4210");
    struct sockaddr_in source_addr;
    socklen_t socklen = sizeof(source_addr);
    while (1) {
        int len = recvfrom(sock, rx_buffer, sizeof(rx_buffer) - 1, 0, (struct sockaddr *)&source_addr, &socklen);
        if (len < 0) {
            ESP_LOGE(TAG, "recvfrom a esuat: errno %d", errno);
            break;
        } else if (len > 0) {
            rx_buffer[len] = '\0';
            for (int i = len - 1; i >= 0; i--) {
                if (rx_buffer[i] == '\r' || rx_buffer[i] == '\n') rx_buffer[i] = '\0';
                else break;
            }
            parse_command(rx_buffer);
        }
    }
    if (sock != -1) close(sock);
    vTaskDelete(NULL);
}

// --- ARGB DRIVER (RMT / WS2812B) ---
static rmt_channel_handle_t rmt_chan = NULL;
static rmt_encoder_handle_t bytes_encoder = NULL;

static void argb_init_rmt(void) {
    rmt_bytes_encoder_config_t encoder_config = {
        .bit0 = {
            .level0 = 1,
            .duration0 = 4,  // ~400ns at 10MHz
            .level1 = 0,
            .duration1 = 8,  // ~800ns
        },
        .bit1 = {
            .level0 = 1,
            .duration0 = 8,  // ~800ns at 10MHz
            .level1 = 0,
            .duration1 = 4,  // ~400ns
        },
        .flags = { .msb_first = 1 },
    };
    ESP_ERROR_CHECK(rmt_new_bytes_encoder(&encoder_config, &bytes_encoder));

    rmt_tx_channel_config_t tx_chan_config = {
        .gpio_num = ARGB_PIN,
        .clk_src = RMT_CLK_SRC_DEFAULT,
        .resolution_hz = 10 * 1000 * 1000, // 10MHz
        .mem_block_symbols = 64,
        .trans_queue_depth = 4,
        .flags = {
            .invert_out = false,
            .with_dma = false,
            .init_level = 0,
        },
    };
    ESP_ERROR_CHECK(rmt_new_tx_channel(&tx_chan_config, &rmt_chan));
    ESP_ERROR_CHECK(rmt_enable(rmt_chan));
}

static void argb_send_frame(uint8_t *grb_buf) {
    rmt_transmit_config_t tx_config = {
        .loop_count = 0,
        .flags = {
            .eot_level = 0,
            .queue_nonblocking = false,
        },
    };
    ESP_ERROR_CHECK(rmt_transmit(rmt_chan, bytes_encoder, grb_buf, NUM_LEDS * 3, &tx_config));
    ESP_ERROR_CHECK(rmt_tx_wait_all_done(rmt_chan, portMAX_DELAY));
}

static void hsv_to_rgb(uint8_t h, uint8_t s, uint8_t v, uint8_t *r, uint8_t *g, uint8_t *b) {
    if (s == 0) {
        *r = v; *g = v; *b = v;
        return;
    }
    uint8_t region = h / 43;
    uint8_t remainder = (h - (region * 43)) * 6;
    uint8_t p = (v * (255 - s)) >> 8;
    uint8_t q = (v * (255 - ((s * remainder) >> 8))) >> 8;
    uint8_t t = (v * (255 - ((s * (255 - remainder)) >> 8))) >> 8;
    switch(region) {
        case 0: *r = v; *g = t; *b = p; break;
        case 1: *r = q; *g = v; *b = p; break;
        case 2: *r = p; *g = v; *b = t; break;
        case 3: *r = p; *g = q; *b = v; break;
        case 4: *r = t; *g = p; *b = v; break;
        default: *r = v; *g = p; *b = q; break;
    }
}

static uint8_t breathe_lut(uint8_t phase) {
    uint16_t v;
    if (phase < 128) v = phase * phase;
    else { uint8_t inv = 255 - phase; v = inv * inv; }
    return (uint8_t)(v >> 7);
}

static void argb_task(void *pvParameter) {
    uint8_t grb_buf[NUM_LEDS * 3];
    uint8_t hue = 0;
    uint8_t breath_phase = 0;
    uint8_t last_mode = 255;

    while (1) {
        uint8_t mode = argb_mode;

        if (mode == 0) {
            for (int i = 0; i < NUM_LEDS * 3; i++) grb_buf[i] = 0;
        }
        else if (mode == 1) {
            for (int i = 0; i < NUM_LEDS; i++) {
                grb_buf[i * 3 + 0] = 255;
                grb_buf[i * 3 + 1] = 255;
                grb_buf[i * 3 + 2] = 255;
            }
        }
        else if (mode == 2) {
            for (int i = 0; i < NUM_LEDS; i++) {
                uint8_t r, g, b;
                uint8_t pixel_hue = hue + (i * 255 / NUM_LEDS);
                hsv_to_rgb(pixel_hue, 255, 255, &r, &g, &b);
                grb_buf[i * 3 + 0] = g;
                grb_buf[i * 3 + 1] = r;
                grb_buf[i * 3 + 2] = b;
            }
            hue += 2;
        }
        else if (mode == 3) {
            uint8_t brightness = breathe_lut(breath_phase);
            for (int i = 0; i < NUM_LEDS; i++) {
                grb_buf[i * 3 + 0] = brightness;
                grb_buf[i * 3 + 1] = brightness;
                grb_buf[i * 3 + 2] = brightness;
            }
            breath_phase += 2;
        }
        else if (mode == 4) {
            float temp = global_temp;
            uint8_t r = 0, g = 0, b = 0;
            if (temp < 25.0) { r = 0; g = 0; b = 255; }
            else if (temp < 30.0) { r = 0; g = 255; b = 0; }
            else if (temp < 35.0) { r = 255; g = 160; b = 0; }
            else { r = 255; g = 0; b = 0; }
            for (int i = 0; i < NUM_LEDS; i++) {
                grb_buf[i * 3 + 0] = g;
                grb_buf[i * 3 + 1] = r;
                grb_buf[i * 3 + 2] = b;
            }
        }

        argb_send_frame(grb_buf);

        if (mode != last_mode) {
            ESP_LOGI(TAG, "ARGB Mode schimbat: %u", mode);
            last_mode = mode;
        }

        vTaskDelay(20 / portTICK_PERIOD_MS); // 50 FPS
    }
}

// --- CONTROL TASK ---
void control_task(void *pvParameter) {
    char buff_temp[32];
    char buff_rpm[32];
    char buff_argb[32];
    float temp_citita = 0.0;

    gpio_set_direction(DHT_PIN, GPIO_MODE_INPUT);
    gpio_set_pull_mode(DHT_PIN, GPIO_PULLUP_ONLY);

    while(1) {
        if (read_dht22(&temp_citita)) {
            global_temp = temp_citita - 0.5;
        } else {
            ESP_LOGW(TAG, "Eroare la citirea DHT22! Folosim ultima valoare cunoscuta.");
        }

        gpio_intr_disable(TACHO_PIN);
        uint32_t count = pulse_count;
        pulse_count = 0;
        gpio_intr_enable(TACHO_PIN);
        global_rpm = count * 15;

        uint32_t duty_cycle = 0;
        if (is_manual_mode) {
            duty_cycle = manual_duty;
        } else {
            if (global_temp < 25.0) duty_cycle = 51;
            else if (global_temp < 28.0) duty_cycle = 102;
            else if (global_temp < 32.0) duty_cycle = 153;
            else if (global_temp < 35.0) duty_cycle = 204;
            else duty_cycle = 255;
        }

        ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, duty_cycle);
        ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0);

        clear_framebuffer(0x0000);

        const char* mode_str = is_manual_mode ? "MANUAL" : "AUTO";
        uint16_t mode_color = is_manual_mode ? 0xF800 : 0x07E0;
        draw_string_to_fb(20, 20, mode_str, mode_color);

        snprintf(buff_temp, sizeof(buff_temp), "Temp: %.1f C", global_temp);
        snprintf(buff_rpm, sizeof(buff_rpm), "RPM: %lu", global_rpm);
        draw_string_to_fb(20, 80, buff_temp, 0xFFFF);
        draw_string_to_fb(20, 140, buff_rpm, 0x07FF);

        const char* argb_labels[NUM_ARGB_MODES] = {"OFF", "WHITE", "RAIN", "BREATH", "TEMP"};
        snprintf(buff_argb, sizeof(buff_argb), "RGB:%s", argb_labels[argb_mode]);
        draw_string_to_fb(20, 200, buff_argb, 0xF81F); // Magenta

        esp_lcd_panel_draw_bitmap(panel_handle, 0, 0, 320, 240, framebuffer);

        vTaskDelay(2000 / portTICK_PERIOD_MS);
    }
}

void app_main(void) {
    ESP_LOGI(TAG, "Pornire sistem Final integrat cu DHT22 si ARGB...");

    gpio_config_t pwr_gpio_config = {
        .mode = GPIO_MODE_OUTPUT, .pin_bit_mask = (1ULL << 10) | (1ULL << 14) | (1ULL << 38)
    };
    gpio_config(&pwr_gpio_config);
    gpio_set_level(10, 1); gpio_set_level(14, 1); gpio_set_level(38, 1);
    vTaskDelay(100 / portTICK_PERIOD_MS);

    log_wifi_sta_mac();

    fan_hardware_init();
    init_display_primitive();
    wifi_init_softap();
    argb_init_rmt();

    xTaskCreate(control_task, "control_task", 4096, NULL, 5, NULL);
    xTaskCreate(udp_server_task, "udp_server_task", 4096, NULL, 5, NULL);
    xTaskCreate(argb_task, "argb_task", 4096, NULL, 5, NULL);
}
