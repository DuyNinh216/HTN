#define BLYNK_TEMPLATE_ID "TMPL6BFOpYTW4"
#define BLYNK_TEMPLATE_NAME "HVAC System"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <stdbool.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/event_groups.h"

#include "esp_log.h"
#include "esp_system.h"
#include "nvs_flash.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_netif.h"

#include "BlynkSimpleEsp32.h"

// --- THƯ VIỆN MÀN HÌNH ---
#include "driver/spi_master.h"
#include "driver/gpio.h"
#include "esp_lcd_panel_io.h"
#include "esp_lcd_panel_vendor.h"
#include "esp_lcd_panel_ops.h"
#include "esp_lcd_ili9341.h"
#include "esp_lvgl_port.h"
#include "lvgl.h"

// --- THƯ VIỆN CẢM BIẾN & MQTT ---
#include "driver/uart.h"
#include "i2c_bus.h"
#include "bme280.h"
#include "mqtt_client.h"
#include "cJSON.h"
#include "esp_crt_bundle.h"

// ==========================================
// CẤU HÌNH
// ==========================================
#define WIFI_SSID      "realme Q5 Pro" // ĐỔI TÊN WIFI 2.4G CỦA BẠN
#define WIFI_PASS      "21062004"

#define BROKER_URL "mqtts://5b63d74006504b07a1f25a84ac516ac6.s1.eu.hivemq.cloud:8883"
#define MQTT_USER      "tien_pc"
#define MQTT_PASS      "Tienpc12345@"
char auth[] = "vQxJJRDMeocHCOM8NhfJAuCWNyvRD1BE";

esp_lcd_panel_handle_t panel_handle = NULL;
esp_mqtt_client_handle_t mqtt_client = NULL;

float real_temp = 25.0;
float real_hum = 60.0;
float real_pm25 = 15.0;
float real_pm10 = 20.0;

int global_ac_status = 0;
int global_ap_status = 0;
int global_ac_temp = 26;
int global_ac_fan = 0;
int global_ac_mode = 0;
int global_ap_fan = 0;
int global_ap_mode = 0;

lv_obj_t *panel_temp, *label_temp, *label_temp_time;
lv_obj_t *panel_hum, *label_hum, *label_hum_time;
lv_obj_t *panel_pm25, *label_pm25, *label_pm_time;
lv_obj_t *panel_pm10, *label_pm10, *label_pm10_time;
lv_obj_t *panel_ac, *label_ac_status;
lv_obj_t *panel_ap, *label_ap_status;
lv_obj_t *panel_status, *label_status;

#define COLOR_GREEN  lv_color_hex(0x00B050)
#define COLOR_RED    lv_color_hex(0xE53935)
#define COLOR_BLACK  lv_color_hex(0x000000)
#define COLOR_WHITE  lv_color_hex(0xFFFFFF)
#define COLOR_ORANGE lv_color_hex(0xF39C12)

static EventGroupHandle_t wifi_event_group;
#define WIFI_CONNECTED_BIT BIT0
static const char *TAG = "HVAC_SYSTEM";

// Đã ép kiểu sang gpio_num_t để thỏa mãn C++
#define LCD_HOST              SPI2_HOST
#define LCD_PIXEL_CLOCK_HZ    (8 * 1000 * 1000)
#define PIN_NUM_SCLK          (gpio_num_t)18
#define PIN_NUM_MOSI          (gpio_num_t)23
#define PIN_NUM_MISO          (gpio_num_t)-1
#define PIN_NUM_LCD_CS        (gpio_num_t)14
#define PIN_NUM_LCD_DC        (gpio_num_t)27
#define PIN_NUM_LCD_RST       (gpio_num_t)33
#define PIN_NUM_BK_LIGHT      (gpio_num_t)32
#define LCD_H_RES             240
#define LCD_V_RES             320

#define I2C_MASTER_SCL_IO      (gpio_num_t)22
#define I2C_MASTER_SDA_IO      (gpio_num_t)21
#define I2C_PORT_NUM           I2C_NUM_0

#define UART_PORT_NUM          UART_NUM_2
#define UART_TX_PIN            25
#define UART_RX_PIN            26

// ==========================================
// MODULE 1: GIAO DIỆN MÀN HÌNH
// ==========================================
void format_duration(int seconds, char *buf, size_t size) {
    if (seconds == 0) {
        buf[0] = '\0';
    } else if (seconds < 60) {
        snprintf(buf, size, "%ds", seconds);
    } else if (seconds < 3600) {
        snprintf(buf, size, "%d'%ds", seconds / 60, seconds % 60);
    } else {
        snprintf(buf, size, "%dh%d'", seconds / 3600, (seconds % 3600) / 60);
    }
}

static void create_sensor_tile(lv_obj_t **panel, lv_obj_t **label_val, lv_obj_t **label_time,
                               const char *title_text, int x, int y, int w, int h) {
    *panel = lv_obj_create(lv_scr_act());
    lv_obj_set_size(*panel, w, h);
    lv_obj_set_pos(*panel, x, y);
    lv_obj_set_style_pad_all(*panel, 2, 0);
    lv_obj_clear_flag(*panel, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_set_style_border_color(*panel, COLOR_GREEN, 0);
    lv_obj_set_style_border_width(*panel, 2, 0);
    lv_obj_set_style_radius(*panel, 0, 0);

    lv_obj_t *title = lv_label_create(*panel);
    lv_label_set_text(title, title_text);
    lv_obj_align(title, LV_ALIGN_TOP_MID, 0, 2);

    *label_val = lv_label_create(*panel);
    lv_label_set_text(*label_val, "--");
    lv_obj_set_style_text_color(*label_val, COLOR_GREEN, 0);
    lv_obj_set_style_text_font(*label_val, &lv_font_montserrat_20, 0);
    lv_obj_align(*label_val, LV_ALIGN_CENTER, 0, 0);

    *label_time = lv_label_create(*panel);
    lv_label_set_text(*label_time, "");
    lv_obj_set_style_text_color(*label_time, COLOR_RED, 0);
    lv_obj_align(*label_time, LV_ALIGN_BOTTOM_MID, 0, 0);
}

static void create_device_tile(lv_obj_t **panel, lv_obj_t **label_status,
                               const char *title_text, int x, int y, int w, int h) {
    *panel = lv_obj_create(lv_scr_act());
    lv_obj_set_size(*panel, w, h);
    lv_obj_set_pos(*panel, x, y);
    lv_obj_set_style_pad_all(*panel, 2, 0);
    lv_obj_clear_flag(*panel, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_set_style_border_color(*panel, COLOR_BLACK, 0);
    lv_obj_set_style_border_width(*panel, 2, 0);
    lv_obj_set_style_radius(*panel, 0, 0);

    lv_obj_t *title = lv_label_create(*panel);
    lv_label_set_text(title, title_text);
    lv_obj_align(title, LV_ALIGN_TOP_MID, 0, 2);

    *label_status = lv_label_create(*panel);
    lv_label_set_text(*label_status, "OFF");
    lv_obj_align(*label_status, LV_ALIGN_CENTER, 0, 8);
}

static void build_hvac_ui(void) {
    lv_obj_set_style_bg_color(lv_scr_act(), COLOR_WHITE, 0);

    lv_obj_t *h = lv_obj_create(lv_scr_act());
    lv_obj_set_size(h, 240, 30);
    lv_obj_set_style_bg_color(h, lv_color_hex(0x0A3D62), 0);
    lv_obj_set_style_radius(h, 0, 0);
    lv_obj_set_style_border_width(h, 0, 0);

    lv_obj_t *title = lv_label_create(h);
    lv_label_set_text(title, "ClimaMentor System");
    lv_obj_set_style_text_color(title, COLOR_WHITE, 0);
    lv_obj_center(title);

    create_sensor_tile(&panel_temp, &label_temp, &label_temp_time, "Temp", 10, 35, 105, 60);
    create_sensor_tile(&panel_hum, &label_hum, &label_hum_time, "Humid", 125, 35, 105, 60);

    create_sensor_tile(&panel_pm25, &label_pm25, &label_pm_time, "PM2.5", 10, 100, 105, 60);
    create_sensor_tile(&panel_pm10, &label_pm10, &label_pm10_time, "PM10", 125, 100, 105, 60);

    create_device_tile(&panel_ac, &label_ac_status, "Dieu hoa", 10, 165, 105, 60);
    create_device_tile(&panel_ap, &label_ap_status, "Loc khi", 125, 165, 105, 60);

    panel_status = lv_obj_create(lv_scr_act());
    lv_obj_set_size(panel_status, 220, 35);
    lv_obj_set_pos(panel_status, 10, 230);
    lv_obj_set_style_border_color(panel_status, COLOR_BLACK, 0);
    lv_obj_set_style_border_width(panel_status, 2, 0);
    lv_obj_set_style_radius(panel_status, 0, 0);

    label_status = lv_label_create(panel_status);
    lv_label_set_text(label_status, "He thong dang doc...");
    lv_obj_center(label_status);
}

// Khởi tạo theo luật C++ chuẩn (dùng biến rỗng {} rồi gán, không được gán thẳng)
static void lcd_init(void) {
    gpio_set_direction(PIN_NUM_BK_LIGHT, GPIO_MODE_OUTPUT);
    gpio_set_level(PIN_NUM_BK_LIGHT, 0);

    spi_bus_config_t buscfg = {};
    buscfg.mosi_io_num = PIN_NUM_MOSI;
    buscfg.miso_io_num = PIN_NUM_MISO;
    buscfg.sclk_io_num = PIN_NUM_SCLK;
    buscfg.quadwp_io_num = -1;
    buscfg.quadhd_io_num = -1;
    buscfg.max_transfer_sz = 240 * 20 * 2;

    spi_bus_initialize(LCD_HOST, &buscfg, SPI_DMA_CH_AUTO);

    esp_lcd_panel_io_handle_t io_handle;
    esp_lcd_panel_io_spi_config_t io_config = {};
    io_config.cs_gpio_num = PIN_NUM_LCD_CS;
    io_config.dc_gpio_num = PIN_NUM_LCD_DC;
    io_config.spi_mode = 0;
    io_config.pclk_hz = LCD_PIXEL_CLOCK_HZ;
    io_config.trans_queue_depth = 10;
    io_config.lcd_cmd_bits = 8;
    io_config.lcd_param_bits = 8;

    esp_lcd_new_panel_io_spi((esp_lcd_spi_bus_handle_t)LCD_HOST, &io_config, &io_handle);

    esp_lcd_panel_dev_config_t panel_config = {};
    panel_config.reset_gpio_num = PIN_NUM_LCD_RST;
    panel_config.rgb_ele_order = LCD_RGB_ELEMENT_ORDER_BGR;
    panel_config.bits_per_pixel = 16;

    esp_lcd_new_panel_ili9341(io_handle, &panel_config, &panel_handle);

    esp_lcd_panel_reset(panel_handle);
    esp_lcd_panel_init(panel_handle);
    esp_lcd_panel_disp_on_off(panel_handle, true);
    esp_lcd_panel_invert_color(panel_handle, false);

    const lvgl_port_cfg_t lvgl_cfg = ESP_LVGL_PORT_INIT_CONFIG();
    lvgl_port_init(&lvgl_cfg);

    lvgl_port_display_cfg_t disp_cfg = {};
    disp_cfg.io_handle = io_handle;
    disp_cfg.panel_handle = panel_handle;
    disp_cfg.buffer_size = 240 * 20;
    disp_cfg.double_buffer = true;
    disp_cfg.hres = 240;
    disp_cfg.vres = 320;
    disp_cfg.rotation.swap_xy = true;
    disp_cfg.rotation.mirror_x = false;
    disp_cfg.rotation.mirror_y = false;

    lvgl_port_add_disp(&disp_cfg);

    if (lvgl_port_lock(1000)) {
        build_hvac_ui();
        lvgl_port_unlock();
    } else {
        ESP_LOGW(TAG, "LVGL lock failed while building UI");
    }

    vTaskDelay(pdMS_TO_TICKS(200));
    gpio_set_level(PIN_NUM_BK_LIGHT, 1);
}

// ==========================================
// MODULE 2: ĐỌC CẢM BIẾN BME280 I2C
// ==========================================
void bme280_task(void *pvParameters) {
    i2c_config_t conf = {};
    conf.mode = I2C_MODE_MASTER;
    conf.sda_io_num = I2C_MASTER_SDA_IO;
    conf.scl_io_num = I2C_MASTER_SCL_IO;
    conf.sda_pullup_en = GPIO_PULLUP_ENABLE;
    conf.scl_pullup_en = GPIO_PULLUP_ENABLE;
    conf.master.clk_speed = 100000;

    i2c_bus_handle_t i2c_bus = i2c_bus_create(I2C_PORT_NUM, &conf);

    bme280_handle_t bme280 = bme280_create(i2c_bus, 0x76);
    if (bme280_default_init(bme280) != ESP_OK) {
        bme280_delete(&bme280); // Đã thêm dấu & theo luật con trỏ của C++
        bme280 = bme280_create(i2c_bus, 0x77);
        bme280_default_init(bme280);
    }

    while (1) {
        if (bme280 != NULL) {
            float temp = 0.0, hum = 0.0;
            if (bme280_read_temperature(bme280, &temp) == ESP_OK) real_temp = temp;
            if (bme280_read_humidity(bme280, &hum) == ESP_OK) real_hum = hum;
        }
        vTaskDelay(2000 / portTICK_PERIOD_MS);
    }
}

// ==========================================
// MODULE 3: ĐỌC CẢM BIẾN NOVA SDS011 UART
// ==========================================
void sds011_task(void *pvParameters) {
    uart_config_t uart_config = {};
    uart_config.baud_rate = 9600;
    uart_config.data_bits = UART_DATA_8_BITS;
    uart_config.parity    = UART_PARITY_DISABLE;
    uart_config.stop_bits = UART_STOP_BITS_1;
    uart_config.flow_ctrl = UART_HW_FLOWCTRL_DISABLE;
    uart_config.source_clk = UART_SCLK_DEFAULT;

    ESP_ERROR_CHECK(uart_param_config(UART_PORT_NUM, &uart_config));

    // SDS011 TX -> ESP32 RX16
    // SDS011 RX -> ESP32 TX17
    ESP_ERROR_CHECK(uart_set_pin(UART_PORT_NUM,
                                 UART_TX_PIN,
                                 UART_RX_PIN,
                                 UART_PIN_NO_CHANGE,
                                 UART_PIN_NO_CHANGE));

    ESP_ERROR_CHECK(uart_driver_install(UART_PORT_NUM, 1024, 0, 0, NULL, 0));

    ESP_LOGI(TAG, "SDS011 UART started: RX=%d TX=%d baud=9600",
             UART_RX_PIN, UART_TX_PIN);

    uint8_t byte;
    uint8_t frame[10];
    int idx = 0;

    while (1) {
        int len = uart_read_bytes(UART_PORT_NUM,
                                  &byte,
                                  1,
                                  pdMS_TO_TICKS(1000));

        if (len == 1) {
            // Tìm byte đầu frame
            if (idx == 0) {
                if (byte == 0xAA) {
                    frame[idx++] = byte;
                }
            }
            // Byte thứ 2 phải là C0
            else if (idx == 1) {
                if (byte == 0xC0) {
                    frame[idx++] = byte;
                } else {
                    idx = 0;
                }
            }
            // Các byte còn lại
            else {
                frame[idx++] = byte;

                if (idx == 10) {
                    idx = 0;

                    if (frame[9] == 0xAB) {
                        uint8_t checksum = 0;
                        for (int i = 2; i <= 7; i++) {
                            checksum += frame[i];
                        }

                        if (checksum == frame[8]) {
                            float pm25 = ((frame[3] << 8) | frame[2]) / 10.0f;
                            float pm10 = ((frame[5] << 8) | frame[4]) / 10.0f;

                            real_pm25 = pm25;
                            real_pm10 = pm10;

                            ESP_LOGI(TAG,
                                     "SDS011 OK: PM2.5=%.1f PM10=%.1f",
                                     pm25,
                                     pm10);
                        } else {
                            ESP_LOGW(TAG,
                                     "SDS011 checksum wrong: calc=0x%02X recv=0x%02X",
                                     checksum,
                                     frame[8]);
                        }
                    } else {
                        ESP_LOGW(TAG, "SDS011 tail wrong: 0x%02X", frame[9]);
                    }
                }
            }
        } else {
            ESP_LOGW(TAG, "No data from SDS011 UART");
        }

        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

// ==========================================
// MODULE 4: LOGIC HIỂN THỊ VÀ TRỄ HYSTERESIS
// ==========================================
void hvac_ui_task(void *pvParameters) {
    bool ac_is_on = false;
    bool ap_is_on = false;
    int temp_timer = 0;
    int pm_timer = 0;

    const int TEMP_HIGH = 30;
    const int TEMP_LOW  = 26;
    const int PM_HIGH = 35;
    const int PM_LOW  = 25;
    const int TRIGGER_SEC = 60;

    while (1) {
        int current_temp = (int)real_temp;
        int current_hum = (int)real_hum;
        int current_pm = (int)real_pm25;
        int current_pm10 = (int)real_pm10;

        if (current_temp >= TEMP_HIGH) {
            temp_timer++;
            if (temp_timer >= TRIGGER_SEC) ac_is_on = true;
        } else {
            if (!ac_is_on) temp_timer = 0; else temp_timer++;
            if (current_temp <= TEMP_LOW) { temp_timer = 0; ac_is_on = false; }
        }

        if (current_pm >= PM_HIGH) {
            pm_timer++;
            if (pm_timer >= TRIGGER_SEC) ap_is_on = true;
        } else {
            if (!ap_is_on) pm_timer = 0; else pm_timer++;
            if (current_pm <= PM_LOW) { pm_timer = 0; ap_is_on = false; }
        }

        global_ac_status = ac_is_on ? 1 : 0;
        global_ap_status = ap_is_on ? 1 : 0;

        if (ac_is_on) {
            global_ac_temp = 26;
            if (current_temp >= 32) { global_ac_mode = 0; global_ac_fan = 4; }
            else if (current_temp >= 30) { global_ac_mode = 0; global_ac_fan = 2; }
            else {
                if (current_hum > 75) { global_ac_mode = 1; global_ac_fan = 1; }
                else { global_ac_mode = 2; global_ac_fan = 1; }
            }
        } else { global_ac_fan = 0; }

        if (ap_is_on) {
            if (current_pm >= 40) { global_ap_mode = 1; global_ap_fan = 4; }
            else if (current_pm >= 30) { global_ap_mode = 0; global_ap_fan = 2; }
            else { global_ap_mode = 2; global_ap_fan = 1; }
        } else { global_ap_fan = 0; }

        if (lvgl_port_lock(1000)) {
            char t_time_str[16], p_time_str[16];
            format_duration(temp_timer, t_time_str, sizeof(t_time_str));
            format_duration(pm_timer, p_time_str, sizeof(p_time_str));

            lv_label_set_text(label_temp_time, t_time_str);
            lv_label_set_text(label_pm_time, p_time_str);
            lv_label_set_text_fmt(label_temp, "%d C", current_temp);
            lv_label_set_text_fmt(label_pm25, "%d", current_pm);
            lv_label_set_text_fmt(label_pm10, "%d", current_pm10);
            lv_label_set_text(label_pm10_time, "");
            lv_label_set_text_fmt(label_hum, "%d %%", current_hum);

            lv_obj_set_style_border_color(panel_temp, (current_temp >= TEMP_HIGH) ? COLOR_RED : (current_temp <= TEMP_LOW ? COLOR_GREEN : COLOR_ORANGE), 0);
            lv_obj_set_style_text_color(label_temp, (current_temp >= TEMP_HIGH) ? COLOR_RED : (current_temp <= TEMP_LOW ? COLOR_GREEN : COLOR_ORANGE), 0);
            lv_obj_set_style_border_color(panel_pm25, (current_pm >= PM_HIGH) ? COLOR_RED : (current_pm <= PM_LOW ? COLOR_GREEN : COLOR_ORANGE), 0);
            lv_obj_set_style_text_color(label_pm25, (current_pm >= PM_HIGH) ? COLOR_RED : (current_pm <= PM_LOW ? COLOR_GREEN : COLOR_ORANGE), 0);

            lv_obj_set_style_border_color(panel_pm10, (current_pm10 >= PM_HIGH) ? COLOR_RED : (current_pm10 <= PM_LOW ? COLOR_GREEN : COLOR_ORANGE), 0);
            lv_obj_set_style_text_color(label_pm10, (current_pm10 >= PM_HIGH) ? COLOR_RED : (current_pm10 <= PM_LOW ? COLOR_GREEN : COLOR_ORANGE), 0);
            lv_label_set_text(label_ac_status, ac_is_on ? "ON" : "OFF");
            lv_obj_set_style_text_color(label_ac_status, ac_is_on ? COLOR_RED : COLOR_BLACK, 0);
            lv_label_set_text(label_ap_status, ap_is_on ? "ON" : "OFF");
            lv_obj_set_style_text_color(label_ap_status, ap_is_on ? COLOR_RED : COLOR_BLACK, 0);

            if (ac_is_on || ap_is_on) {
                lv_obj_set_style_bg_color(panel_status, COLOR_RED, 0);
                lv_obj_set_style_border_color(panel_status, COLOR_RED, 0);
                lv_obj_set_style_text_color(label_status, COLOR_WHITE, 0);
                lv_label_set_text(label_status, "THIET BI DANG XU LY...");
            } else {
                lv_obj_set_style_bg_color(panel_status, COLOR_WHITE, 0);
                lv_obj_set_style_border_color(panel_status, COLOR_BLACK, 0);
                lv_obj_set_style_text_color(label_status, COLOR_BLACK, 0);
                lv_label_set_text(label_status, "He thong an toan");
            }
            lvgl_port_unlock();
        }
        vTaskDelay(1000 / portTICK_PERIOD_MS);
    }
}


static const char* wifi_reason_to_text(uint8_t reason)
{
    switch (reason) {
        case WIFI_REASON_NO_AP_FOUND:
            return "NO_AP_FOUND: Khong tim thay WiFi / WiFi 5GHz / SSID sai";
        case WIFI_REASON_AUTH_FAIL:
            return "AUTH_FAIL: Sai mat khau hoac kieu bao mat khong hop";
        case WIFI_REASON_ASSOC_FAIL:
            return "ASSOC_FAIL: Router/AP tu choi ket noi";
        case WIFI_REASON_HANDSHAKE_TIMEOUT:
            return "HANDSHAKE_TIMEOUT: Loi bat tay WPA, mat khau/bao mat/nguon yeu";
        case WIFI_REASON_BEACON_TIMEOUT:
            return "BEACON_TIMEOUT: Mat song WiFi, RSSI yeu hoac nguon sut";
        case WIFI_REASON_CONNECTION_FAIL:
            return "CONNECTION_FAIL: Ket noi that bai";
        default:
            return "UNKNOWN";
    }
}

static void wifi_event_handler(void *arg,
                               esp_event_base_t event_base,
                               int32_t event_id,
                               void *event_data)
{
    if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_DISCONNECTED) {
        wifi_event_sta_disconnected_t *disc =
            (wifi_event_sta_disconnected_t *)event_data;

        ESP_LOGW(TAG,
                 "WiFi disconnected, reason=%d (%s), reconnecting...",
                 disc->reason,
                 wifi_reason_to_text(disc->reason));

        xEventGroupClearBits(wifi_event_group, WIFI_CONNECTED_BIT);
        esp_wifi_connect();
    }

    if (event_base == IP_EVENT && event_id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t *event = (ip_event_got_ip_t *) event_data;
        ESP_LOGI(TAG, "WiFi got IP: " IPSTR, IP2STR(&event->ip_info.ip));
        xEventGroupSetBits(wifi_event_group, WIFI_CONNECTED_BIT);
    }
}
// ==========================================
// WIFI & MQTT MODULE
// ==========================================
void wifi_init_sta(void) {
    ESP_ERROR_CHECK(nvs_flash_init());
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());

    wifi_event_group = xEventGroupCreate();

    esp_netif_create_default_wifi_sta();

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));

    ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT,
                                               ESP_EVENT_ANY_ID,
                                               &wifi_event_handler,
                                               NULL));

    ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT,
                                               IP_EVENT_STA_GOT_IP,
                                               &wifi_event_handler,
                                               NULL));

    wifi_config_t wifi_config = {};
    strcpy((char*)wifi_config.sta.ssid, WIFI_SSID);
    strcpy((char*)wifi_config.sta.password, WIFI_PASS);

    wifi_config.sta.threshold.authmode = WIFI_AUTH_WPA2_PSK;
    wifi_config.sta.pmf_cfg.capable = true;
    wifi_config.sta.pmf_cfg.required = false;
    wifi_config.sta.scan_method = WIFI_ALL_CHANNEL_SCAN;
    wifi_config.sta.sort_method = WIFI_CONNECT_AP_BY_SIGNAL;

    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wifi_config));

    esp_wifi_set_ps(WIFI_PS_NONE);

    ESP_ERROR_CHECK(esp_wifi_start());
    ESP_ERROR_CHECK(esp_wifi_connect());

    ESP_LOGI(TAG, "WiFi Connecting...");
}

void mqtt_task(void *pvParameters) {
    xEventGroupWaitBits(wifi_event_group,
                        WIFI_CONNECTED_BIT,
                        pdFALSE,
                        pdTRUE,
                        portMAX_DELAY);

    vTaskDelay(pdMS_TO_TICKS(3000));

    esp_mqtt_client_config_t mqtt_cfg = {};
    mqtt_cfg.broker.address.uri = BROKER_URL;
    mqtt_cfg.credentials.username = MQTT_USER;
    mqtt_cfg.credentials.authentication.password = MQTT_PASS;
    mqtt_cfg.broker.verification.crt_bundle_attach = esp_crt_bundle_attach;

    mqtt_client = esp_mqtt_client_init(&mqtt_cfg);

    if (mqtt_client == NULL) {
        ESP_LOGE(TAG, "MQTT client init failed.");
        vTaskDelete(NULL);
        return;
    }

    esp_mqtt_client_start(mqtt_client);

    while (1) {
        cJSON *root = cJSON_CreateObject();
        cJSON_AddNumberToObject(root, "temp", real_temp);
        cJSON_AddNumberToObject(root, "hum", real_hum);
        cJSON_AddNumberToObject(root, "pm25", real_pm25);
        cJSON_AddNumberToObject(root, "pm10", real_pm10);
        char *json_str = cJSON_PrintUnformatted(root);

        cJSON *ctrl = cJSON_CreateObject();
        cJSON_AddNumberToObject(ctrl, "ac", global_ac_status);
        cJSON_AddNumberToObject(ctrl, "ac_t", global_ac_temp);
        cJSON_AddNumberToObject(ctrl, "ac_f", global_ac_fan);
        cJSON_AddNumberToObject(ctrl, "ac_m", global_ac_mode);
        cJSON_AddNumberToObject(ctrl, "ap", global_ap_status);
        cJSON_AddNumberToObject(ctrl, "ap_pm", (int)real_pm25);
        cJSON_AddNumberToObject(ctrl, "ap_pm10", (int)real_pm10);
        cJSON_AddNumberToObject(ctrl, "ap_f", global_ap_fan);
        cJSON_AddNumberToObject(ctrl, "ap_m", global_ap_mode);
        char *ctrl_str = cJSON_PrintUnformatted(ctrl);

        if (mqtt_client && json_str && ctrl_str) {
            esp_mqtt_client_publish(mqtt_client, "home/hvac/data", json_str, 0, 1, 0);
            esp_mqtt_client_publish(mqtt_client, "home/hvac/control", ctrl_str, 0, 1, 0);
        }

        if (root) cJSON_Delete(root);
        if (json_str) free(json_str);
        if (ctrl) cJSON_Delete(ctrl);
        if (ctrl_str) free(ctrl_str);

        vTaskDelay(10000 / portTICK_PERIOD_MS);
    }
}

// Hàm helper đơn giản
const char* get_mode_name(int mode){
    switch(mode) {
        case 0: return"Auto";
        case 1: return"Cool";
        case 2: return"Dry";
        default: return"Unknown";
    }
}
// ==========================================
// TASK BLYNK KHÔNG CHẶN (CHỐNG SẬP MẠCH)
// ==========================================
void blynk_task(void *pvParameters) {
    xEventGroupWaitBits(wifi_event_group,
                        WIFI_CONNECTED_BIT,
                        pdFALSE,
                        pdTRUE,
                        portMAX_DELAY);

    vTaskDelay(pdMS_TO_TICKS(5000));

    Blynk.config(auth, "blynk.cloud", 80);

    while (1) {
        if (!Blynk.connected()) {
            ESP_LOGW(TAG, "Blynk not connected, trying reconnect...");
            Blynk.connect(3000);   // thử connect tối đa 3 giây, không treo lâu
        }

        Blynk.run();

        if (Blynk.connected()) {
            Blynk.virtualWrite(V0, real_temp);
            Blynk.virtualWrite(V1, real_hum);
            Blynk.virtualWrite(V2, (int)real_pm25);
            Blynk.virtualWrite(V3, (int)real_pm10);

            Blynk.virtualWrite(V10, global_ac_status);
            Blynk.virtualWrite(V11, global_ac_temp);
            Blynk.virtualWrite(V12, global_ac_fan);
            Blynk.virtualWrite(V13, global_ac_mode);

            Blynk.virtualWrite(V20, global_ap_status);
            Blynk.virtualWrite(V21, global_ap_fan);
            Blynk.virtualWrite(V22, global_ap_mode);
        }

        // Không gửi/resolve DNS quá dày
        vTaskDelay(pdMS_TO_TICKS(5000));
    }
}
// ==========================================
// HÀM MAIN CẦN ĐƯỢC BỌC TRONG C
// ==========================================
extern "C" {
    void app_main(void);
}

void app_main(void) {
    lcd_init();
    vTaskDelay(pdMS_TO_TICKS(1000));

    wifi_init_sta();
    vTaskDelay(pdMS_TO_TICKS(5000));   // tăng từ 2s lên 5s để WiFi lấy IP/DNS ổn định

    xTaskCreate(&bme280_task, "bme280_task", 4096, NULL, 5, NULL);
    xTaskCreate(&sds011_task, "sds011_task", 4096, NULL, 5, NULL);
    xTaskCreate(&hvac_ui_task, "hvac_ui_task", 8192, NULL, 5, NULL);

    // MQTT chạy trước
    xTaskCreate(&mqtt_task, "mqtt_task", 8192, NULL, 4, NULL);

    // Blynk chạy sau cùng, ưu tiên thấp hơn
    vTaskDelay(pdMS_TO_TICKS(5000));
    xTaskCreate(&blynk_task, "blynk_task", 8192, NULL, 3, NULL);
}