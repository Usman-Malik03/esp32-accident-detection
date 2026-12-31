/* ESP32 vehicle accident detection and driver behaviour monitor */
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <math.h>
#include <stdbool.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "freertos/queue.h"
#include "freertos/event_groups.h"
#include "driver/gpio.h"
#include "driver/uart.h"
#include "driver/i2c_master.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "nvs_flash.h"
#include "esp_http_client.h"
#include "esp_crt_bundle.h"

static const char *TAG = "ACCIDENT";

#define WIFI_SSID      "YOUR_WIFI_SSID"
#define WIFI_PASS      "YOUR_WIFI_PASSWORD"
#define FIREBASE_URL   "https://YOUR_PROJECT_ID-default-rtdb.YOUR_REGION.firebasedatabase.app"
#define DEVICE_ID      "YOUR_DEVICE_ID"
#define LIVE_PERIOD_MS 5000

#define PIN_SDA        22
#define PIN_SCL        21
#define PIN_GPS_RX     26
#define PIN_GPS_TX     27
#define PIN_BUTTON     32
#define PIN_BUZZER     33

#define MPU_ADDR_A     0x68
#define MPU_ADDR_B     0x69
#define ACC_CFG_VAL    0x18
#define ACC_LSB_G      2048.0f
#define GYR_LSB_DPS    65.5f
#define ACC_OFF_X      (-232)
#define ACC_OFF_Y      3
#define ACC_OFF_Z      447
#define GYR_OFF_X      (-28)
#define GYR_OFF_Y      182
#define GYR_OFF_Z      62

static float off_ax = ACC_OFF_X, off_ay = ACC_OFF_Y, off_az = ACC_OFF_Z;
static float off_gx = GYR_OFF_X, off_gy = GYR_OFF_Y, off_gz = GYR_OFF_Z;

#define CRASH_G         4.0f
#define CRASH_SAMPLES   2
#define SENSOR_LOSS_MS  1000
#define COUNTDOWN_MS    10000
#define LOCKOUT_MS      3000
#define GPS_STILL_KMH   4.5f
#define GPS_MIN_SATS    5
#define GPS_MAX_HDOP    2.5f

#define FWD_AXIS        'X'
#define FWD_SIGN        (+1)
#define BENCH_TEST      1
#define BEHAV_MIN_KMH   10.0f
#define BRAKE_G         0.35f
#define ACCEL_G         0.30f
#define CORNER_G        0.35f
#define EVENT_MIN_MS    200
#define LP_ALPHA        0.08f
#define BIAS_ALPHA      0.002f
#define SPEED_LIMIT_KMH 80.0f
#define OVERSPEED_S     3
#define PEN_BRAKE       4
#define PEN_ACCEL       3
#define PEN_CORNER      3
#define PEN_OVER        5

typedef struct {
    bool   rmc_valid;
    int    fixq, sats;
    float  hdop, speed_kmh;
    double lat, lon;
} gps_t;

typedef struct {
    char   type[12];
    float  peak_g, speed_kmh, hdop;
    int    sats, age_s;
    bool   has_pos, live;
    double lat, lon;
} alert_t;

typedef struct {
    int64_t start;
    bool    latched;
} evt_t;

static gps_t g_gps;
static gps_t g_last;
static bool  g_have_last = false;
static int64_t g_last_ms = 0;
static SemaphoreHandle_t g_mtx;
static QueueHandle_t g_alertq;
static EventGroupHandle_t g_wifi_ev;
#define WIFI_UP BIT0

static i2c_master_dev_handle_t g_mpu;
static bool g_mpu_ok = false;

static volatile float g_mag = 1.0f, g_gyro = 0.0f;
static volatile bool  g_crash = false;
static volatile float g_peak = 0.0f;
static volatile uint32_t g_gps_bytes = 0;
static volatile uint32_t g_gps_nmea  = 0;

static volatile float g_speed  = 0.0f;
static volatile bool  g_fix_ok = false;

static volatile float g_lon_g = 0.0f, g_lat_g = 0.0f;
static volatile int   g_brake = 0, g_accel = 0, g_corner = 0, g_over = 0;

typedef enum { ST_IDLE, ST_COUNTDOWN, ST_ALERT } state_t;
static volatile state_t g_state = ST_IDLE;

static int driver_score(void)
{
    int s = 100 - PEN_BRAKE * g_brake - PEN_ACCEL * g_accel - PEN_CORNER * g_corner - PEN_OVER * g_over;
    return s < 0 ? 0 : s;
}

static double nmea_deg(const char *s, const char *hemi)
{
    if (!s[0]) return 0.0;
    double v = atof(s);
    int d = (int)(v / 100.0);
    double deg = d + (v - d * 100.0) / 60.0;
    if (hemi[0] == 'S' || hemi[0] == 'W') deg = -deg;
    return deg;
}

static bool gps_is_good(const gps_t *g)
{
    return g->rmc_valid && g->fixq > 0 && g->sats >= GPS_MIN_SATS &&
           g->hdop > 0.0f && g->hdop <= GPS_MAX_HDOP;
}

static void nmea_handle(char *line)
{
    char *star = strchr(line, '*');
    if (!star) return;
    uint8_t cs = 0;
    for (char *p = line; p < star; p++) cs ^= (uint8_t)*p;
    if (cs != (uint8_t)strtol(star + 1, NULL, 16)) return;
    *star = 0;
    g_gps_nmea++;

    char *f[20];
    int n = 0;
    f[n++] = line;
    for (char *p = line; *p && n < 20; p++) {
        if (*p == ',') { *p = 0; f[n++] = p + 1; }
    }
    if (n < 7 || strlen(f[0]) < 5) return;
    const char *id = f[0] + 2;

    xSemaphoreTake(g_mtx, portMAX_DELAY);
    if (!strcmp(id, "RMC") && n >= 8) {
        g_gps.rmc_valid = (f[2][0] == 'A');
        if (g_gps.rmc_valid) {
            g_gps.lat = nmea_deg(f[3], f[4]);
            g_gps.lon = nmea_deg(f[5], f[6]);
            float kmh = (float)atof(f[7]) * 1.852f;
            g_gps.speed_kmh = (kmh < GPS_STILL_KMH) ? 0.0f : kmh;
        }
    } else if (!strcmp(id, "GGA") && n >= 9) {
        g_gps.fixq = atoi(f[6]);
        g_gps.sats = atoi(f[7]);
        g_gps.hdop = (float)atof(f[8]);
    }
    g_speed  = g_gps.speed_kmh;
    g_fix_ok = gps_is_good(&g_gps);
    xSemaphoreGive(g_mtx);
}

static void gps_snapshot(gps_t *out, bool *good)
{
    xSemaphoreTake(g_mtx, portMAX_DELAY);
    *out = g_gps;
    *good = gps_is_good(out);
    if (*good) {
        g_last = *out;
        g_have_last = true;
        g_last_ms = esp_timer_get_time() / 1000;
    }
    xSemaphoreGive(g_mtx);
}

static void gps_task(void *arg)
{
    uart_config_t cfg = {
        .baud_rate = 9600,
        .data_bits = UART_DATA_8_BITS,
        .parity    = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    ESP_ERROR_CHECK(uart_driver_install(UART_NUM_2, 2048, 0, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(UART_NUM_2, &cfg));
    ESP_ERROR_CHECK(uart_set_pin(UART_NUM_2, PIN_GPS_TX, PIN_GPS_RX,
                                 UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));

    const uint8_t rate5hz[] = {0xB5,0x62,0x06,0x08,0x06,0x00,0xC8,0x00,0x01,0x00,0x01,0x00,0xDE,0x6A};
    uart_write_bytes(UART_NUM_2, rate5hz, sizeof(rate5hz));

    char line[128];
    int len = 0;
    uint8_t buf[128];
    while (1) {
        int r = uart_read_bytes(UART_NUM_2, buf, sizeof(buf), pdMS_TO_TICKS(100));
        if (r > 0) g_gps_bytes += (uint32_t)r;
        for (int i = 0; i < r; i++) {
            char c = (char)buf[i];
            if (c == '$') { len = 0; }
            else if (c == '\n') {
                if (len > 0) { line[len] = 0; nmea_handle(line); }
                len = 0;
            } else if (c != '\r' && len < (int)sizeof(line) - 1) {
                line[len++] = c;
            }
        }
    }
}

static esp_err_t mpu_write(uint8_t reg, uint8_t val)
{
    uint8_t d[2] = {reg, val};
    return i2c_master_transmit(g_mpu, d, 2, 100);
}

static esp_err_t mpu_config(void)
{
    if (mpu_write(0x6B, 0x80) != ESP_OK) return ESP_FAIL;
    vTaskDelay(pdMS_TO_TICKS(100));
    if (mpu_write(0x6B, 0x01) != ESP_OK) return ESP_FAIL;
    if (mpu_write(0x19, 4) != ESP_OK) return ESP_FAIL;
    if (mpu_write(0x1A, 3) != ESP_OK) return ESP_FAIL;
    if (mpu_write(0x1B, 0x08) != ESP_OK) return ESP_FAIL;
    if (mpu_write(0x1C, ACC_CFG_VAL) != ESP_OK) return ESP_FAIL;
    return ESP_OK;
}

static esp_err_t mpu_init(void)
{
    i2c_master_bus_config_t bc = {
        .i2c_port = I2C_NUM_0,
        .sda_io_num = PIN_SDA,
        .scl_io_num = PIN_SCL,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    i2c_master_bus_handle_t bus;
    ESP_ERROR_CHECK(i2c_new_master_bus(&bc, &bus));

    int found = 0;
    for (int a = 0x08; a < 0x78; a++) {
        if (i2c_master_probe(bus, a, 50) == ESP_OK) {
            ESP_LOGI(TAG, "I2C device found at 0x%02X", a);
            found++;
        }
    }
    if (!found) {
        ESP_LOGE(TAG, "I2C scan: NOTHING answered (check MPU6050 power and SDA/SCL wires)");
    }

    uint8_t addr = MPU_ADDR_A;
    if (i2c_master_probe(bus, MPU_ADDR_A, 50) != ESP_OK &&
        i2c_master_probe(bus, MPU_ADDR_B, 50) == ESP_OK) {
        addr = MPU_ADDR_B;
        ESP_LOGW(TAG, "MPU answers at 0x69 (AD0 is high), using that");
    }

    i2c_device_config_t dc = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = addr,
        .scl_speed_hz = 100000,
    };
    ESP_ERROR_CHECK(i2c_master_bus_add_device(bus, &dc, &g_mpu));

    uint8_t reg = 0x75, who = 0;
    esp_err_t e = i2c_master_transmit_receive(g_mpu, &reg, 1, &who, 1, 100);
    if (e != ESP_OK) return e;
    ESP_LOGI(TAG, "MPU WHO_AM_I = 0x%02X", who);

    return mpu_config();
}

static bool detect(evt_t *e, float v, float thr, int64_t now_ms)
{
    if (e->latched) {
        if (v < thr * 0.6f) e->latched = false;
        return false;
    }
    if (v > thr) {
        if (!e->start) e->start = now_ms;
        if (now_ms - e->start >= EVENT_MIN_MS) {
            e->start = 0;
            e->latched = true;
            return true;
        }
    } else {
        e->start = 0;
    }
    return false;
}

static void mpu_calibrate(void)
{
    uint8_t reg = 0x3B, b[14];
    long sa[3] = {0, 0, 0}, sg[3] = {0, 0, 0};
    int gmin[3] = {32767, 32767, 32767}, gmax[3] = {-32768, -32768, -32768};
    int n = 0;

    vTaskDelay(pdMS_TO_TICKS(500));
    for (int i = 0; i < 400 && n < 200; i++) {
        vTaskDelay(pdMS_TO_TICKS(10));
        if (i2c_master_transmit_receive(g_mpu, &reg, 1, b, 14, 20) != ESP_OK) continue;
        int16_t a[3] = {(int16_t)((b[0] << 8) | b[1]), (int16_t)((b[2] << 8) | b[3]), (int16_t)((b[4] << 8) | b[5])};
        int16_t g[3] = {(int16_t)((b[8] << 8) | b[9]), (int16_t)((b[10] << 8) | b[11]), (int16_t)((b[12] << 8) | b[13])};
        for (int k = 0; k < 3; k++) {
            sa[k] += a[k];
            sg[k] += g[k];
            if (g[k] < gmin[k]) gmin[k] = g[k];
            if (g[k] > gmax[k]) gmax[k] = g[k];
        }
        n++;
    }
    if (n < 200) {
        ESP_LOGW(TAG, "Calibration: too few samples, keeping old offsets");
        return;
    }
    float ax = sa[0] / (float)n, ay = sa[1] / (float)n, az = sa[2] / (float)n;
    bool steady = true;
    for (int k = 0; k < 3; k++) if (gmax[k] - gmin[k] > 300) steady = false;
    bool flat = fabsf(ax) < 700 && fabsf(ay) < 700 && az > 1700 && az < 2400;
    if (!steady || !flat) {
        ESP_LOGW(TAG, "Calibration skipped (board moving or not flat, component side up), keeping old offsets");
        return;
    }
    off_ax = ax;  off_ay = ay;  off_az = az - ACC_LSB_G;
    off_gx = sg[0] / (float)n;  off_gy = sg[1] / (float)n;  off_gz = sg[2] / (float)n;
    ESP_LOGI(TAG, "Calibrated: acc off %.0f %.0f %.0f, gyro off %.0f %.0f %.0f",
             off_ax, off_ay, off_az, off_gx, off_gy, off_gz);
}

static void imu_task(void *arg)
{
    mpu_calibrate();

    uint8_t reg = 0x3B, b[14];
    TickType_t last = xTaskGetTickCount();
    int64_t last_hit = 0;
    int fails = 0, chk = 0, skip = 0, above = 0;

    float bias_f = 0, bias_l = 0, lon_f = 0, lat_f = 0;
    evt_t eb = {0}, ea = {0}, ec = {0};

    while (1) {
        vTaskDelayUntil(&last, pdMS_TO_TICKS(10));

        if (++chk >= 20) {
            chk = 0;
            uint8_t r = 0x1C, v = 0;
            if (i2c_master_transmit_receive(g_mpu, &r, 1, &v, 1, 20) == ESP_OK && v != ACC_CFG_VAL) {
                ESP_LOGW(TAG, "MPU lost its settings (0x%02X), re-configuring", v);
                if (esp_timer_get_time() - last_hit < (int64_t)SENSOR_LOSS_MS * 1000) {
                    g_crash = true;
                    ESP_LOGW(TAG, "Sensor reset right after a %.2f g hit - counted as a crash", g_peak);
                }
                mpu_config();
                skip = 20;
                above = 0;
                continue;
            }
        }

        if (i2c_master_transmit_receive(g_mpu, &reg, 1, b, 14, 20) != ESP_OK) {
            if (fails == 0 && esp_timer_get_time() - last_hit < (int64_t)SENSOR_LOSS_MS * 1000) {
                g_crash = true;
                ESP_LOGW(TAG, "Sensor lost right after a %.2f g hit - counted as a crash", g_peak);
            }
            if (++fails % 100 == 1) ESP_LOGE(TAG, "MPU read failed (%d)", fails);
            if (fails % 50 == 0) {
                mpu_config();
            }
            skip = 20;
            above = 0;
            continue;
        }
        fails = 0;
        if (skip > 0) { skip--; continue; }

        int16_t ax = (int16_t)((b[0] << 8) | b[1]);
        int16_t ay = (int16_t)((b[2] << 8) | b[3]);
        int16_t az = (int16_t)((b[4] << 8) | b[5]);
        int16_t gx = (int16_t)((b[8] << 8) | b[9]);
        int16_t gy = (int16_t)((b[10] << 8) | b[11]);
        int16_t gz = (int16_t)((b[12] << 8) | b[13]);

        float fx = (ax - off_ax) / ACC_LSB_G;
        float fy = (ay - off_ay) / ACC_LSB_G;
        float fz = (az - off_az) / ACC_LSB_G;
        float rx = (gx - off_gx) / GYR_LSB_DPS;
        float ry = (gy - off_gy) / GYR_LSB_DPS;
        float rz = (gz - off_gz) / GYR_LSB_DPS;

        float mag = sqrtf(fx * fx + fy * fy + fz * fz);
        float gm  = sqrtf(rx * rx + ry * ry + rz * rz);
        g_mag = mag;
        g_gyro = gm;

        if (mag > CRASH_G) {
            last_hit = esp_timer_get_time();
            if (mag > g_peak) g_peak = mag;
            if (++above >= CRASH_SAMPLES) g_crash = true;
        } else {
            above = 0;
        }

        float fwd = FWD_SIGN * ((FWD_AXIS == 'X') ? fx : fy);
        float lat = (FWD_AXIS == 'X') ? fy : fx;

        bool still = g_fix_ok && g_speed == 0.0f && gm < 15.0f && fabsf(mag - 1.0f) < 0.1f;
        if (still) {
            bias_f += BIAS_ALPHA * (fwd - bias_f);
            bias_l += BIAS_ALPHA * (lat - bias_l);
        }
        lon_f += LP_ALPHA * ((fwd - bias_f) - lon_f);
        lat_f += LP_ALPHA * ((lat - bias_l) - lat_f);
        g_lon_g = lon_f;
        g_lat_g = lat_f;

        bool judge = (BENCH_TEST || (g_fix_ok && g_speed >= BEHAV_MIN_KMH)) &&
                     mag < 2.0f && g_state == ST_IDLE;
        if (!judge) {
            eb.start = ea.start = ec.start = 0;
            eb.latched = ea.latched = ec.latched = false;
        } else {
            int64_t t = esp_timer_get_time() / 1000;
            if (detect(&eb, -lon_f, BRAKE_G, t)) {
                g_brake++;
                ESP_LOGW(TAG, "HARSH BRAKING #%d (%.2f g)", g_brake, -lon_f);
            }
            if (detect(&ea, lon_f, ACCEL_G, t)) {
                g_accel++;
                ESP_LOGW(TAG, "HARSH ACCELERATION #%d (%.2f g)", g_accel, lon_f);
            }
            if (detect(&ec, fabsf(lat_f), CORNER_G, t)) {
                g_corner++;
                ESP_LOGW(TAG, "HARSH CORNERING #%d (%.2f g)", g_corner, fabsf(lat_f));
            }
        }
    }
}

static void wifi_evt(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_START) {
        esp_wifi_connect();
    } else if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        xEventGroupClearBits(g_wifi_ev, WIFI_UP);
        esp_wifi_connect();
    } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        ESP_LOGI(TAG, "Wi-Fi connected");
        xEventGroupSetBits(g_wifi_ev, WIFI_UP);
    }
}

static void wifi_start(void)
{
    g_wifi_ev = xEventGroupCreate();
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_sta();

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));
    ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, wifi_evt, NULL));
    ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, wifi_evt, NULL));

    wifi_config_t wc;
    memset(&wc, 0, sizeof(wc));
    strncpy((char *)wc.sta.ssid, WIFI_SSID, sizeof(wc.sta.ssid) - 1);
    strncpy((char *)wc.sta.password, WIFI_PASS, sizeof(wc.sta.password) - 1);
    wc.sta.pmf_cfg.capable = true;
    wc.sta.pmf_cfg.required = false;

    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wc));
    ESP_ERROR_CHECK(esp_wifi_start());
    ESP_ERROR_CHECK(esp_wifi_set_max_tx_power(44));   // 11 dBm, lowers current peaks on battery
}

static bool http_send(esp_http_client_method_t method, const char *path, const char *body)
{
    char url[200];
    snprintf(url, sizeof(url), "%s%s", FIREBASE_URL, path);

    esp_http_client_config_t cfg = {
        .url = url,
        .method = method,
        .timeout_ms = 8000,
        .crt_bundle_attach = esp_crt_bundle_attach,
    };
    esp_http_client_handle_t c = esp_http_client_init(&cfg);
    if (!c) return false;
    esp_http_client_set_header(c, "Content-Type", "application/json");
    esp_http_client_set_post_field(c, body, strlen(body));

    esp_err_t e = esp_http_client_perform(c);
    int code = esp_http_client_get_status_code(c);
    esp_http_client_cleanup(c);

    if (e != ESP_OK || code != 200) {
        ESP_LOGW(TAG, "Firebase request failed (%s, HTTP %d)", esp_err_to_name(e), code);
        return false;
    }
    return true;
}

static bool post_alert(const alert_t *a)
{
    char body[480];
    int n = snprintf(body, sizeof(body),
        "{\"device\":\"%s\",\"type\":\"%s\",\"peak_g\":%.2f,\"speed\":%.1f,\"sats\":%d,\"hdop\":%.1f,"
        "\"has_pos\":%s,\"live_fix\":%s,\"age_s\":%d",
        DEVICE_ID, a->type, a->peak_g, a->speed_kmh, a->sats, a->hdop,
        a->has_pos ? "true" : "false", a->live ? "true" : "false", a->age_s);
    if (a->has_pos) {
        n += snprintf(body + n, sizeof(body) - n,
            ",\"lat\":%.6f,\"lon\":%.6f,\"maps\":\"https://maps.google.com/?q=%.6f,%.6f\"",
            a->lat, a->lon, a->lat, a->lon);
    }
    snprintf(body + n, sizeof(body) - n, ",\"ts\":{\".sv\":\"timestamp\"}}");
    return http_send(HTTP_METHOD_POST, "/alerts.json", body);
}

static void put_live(void)
{
    gps_t g;
    bool good;
    gps_snapshot(&g, &good);

    char path[64], body[480];
    snprintf(path, sizeof(path), "/devices/%s/live.json", DEVICE_ID);
    snprintf(body, sizeof(body),
        "{\"state\":%d,\"fix\":%s,\"lat\":%.6f,\"lon\":%.6f,\"speed\":%.1f,\"sats\":%d,"
        "\"hdop\":%.1f,\"g\":%.2f,\"harsh\":%d,\"brake\":%d,\"accel\":%d,\"corner\":%d,"
        "\"over\":%d,\"score\":%d,\"ts\":{\".sv\":\"timestamp\"}}",
        (int)g_state, good ? "true" : "false", g.lat, g.lon, g.speed_kmh, g.sats,
        g.hdop, g_mag, g_brake + g_accel + g_corner + g_over,
        g_brake, g_accel, g_corner, g_over, driver_score());
    http_send(HTTP_METHOD_PUT, path, body);
}

static void cloud_task(void *arg)
{
    alert_t a;
    int64_t last_live = 0;
    while (1) {
        if (xQueueReceive(g_alertq, &a, pdMS_TO_TICKS(500)) == pdTRUE) {
            while (!(xEventGroupGetBits(g_wifi_ev) & WIFI_UP) || !post_alert(&a)) {
                ESP_LOGW(TAG, "Alert not uploaded yet (Wi-Fi/Firebase), retrying in 3 s");
                vTaskDelay(pdMS_TO_TICKS(3000));
            }
            ESP_LOGI(TAG, "Alert uploaded to Firebase");
            continue;
        }
        int64_t now = esp_timer_get_time() / 1000;
        if ((xEventGroupGetBits(g_wifi_ev) & WIFI_UP) && now - last_live >= LIVE_PERIOD_MS) {
            last_live = now;
            put_live();
        }
    }
}

static void send_alert(const char *reason)
{
    gps_t g;
    bool good;
    gps_snapshot(&g, &good);

    alert_t a;
    memset(&a, 0, sizeof(a));
    strncpy(a.type, reason, sizeof(a.type) - 1);
    a.peak_g = g_peak;
    a.speed_kmh = g.speed_kmh;
    a.sats = g.sats;
    a.hdop = g.hdop;

    xSemaphoreTake(g_mtx, portMAX_DELAY);
    if (good) {
        a.has_pos = true;
        a.live = true;
        a.lat = g.lat;
        a.lon = g.lon;
    } else if (g_have_last) {
        a.has_pos = true;
        a.live = false;
        a.lat = g_last.lat;
        a.lon = g_last.lon;
        a.sats = g_last.sats;
        a.hdop = g_last.hdop;
        a.age_s = (int)((esp_timer_get_time() / 1000 - g_last_ms) / 1000);
    }
    xSemaphoreGive(g_mtx);

    ESP_LOGE(TAG, "=== %s ALERT === peak %.2f g, speed %.1f km/h", reason, a.peak_g, a.speed_kmh);
    if (a.has_pos) {
        ESP_LOGE(TAG, "Location%s: %.6f, %.6f", a.live ? "" : " (last known)", a.lat, a.lon);
        ESP_LOGE(TAG, "https://maps.google.com/?q=%.6f,%.6f", a.lat, a.lon);
    } else {
        ESP_LOGE(TAG, "No GPS position available yet");
    }

    if (xQueueSend(g_alertq, &a, 0) != pdTRUE) {
        ESP_LOGE(TAG, "Alert queue full, alert not queued");
    }
}

static bool button_pressed_event(void)
{
    static int stable = 1, cnt = 0, last = 1;
    int raw = gpio_get_level(PIN_BUTTON);
    if (raw == last) { if (cnt < 3) cnt++; } else { cnt = 0; last = raw; }
    if (cnt >= 3 && stable != last) {
        stable = last;
        return stable == 0;
    }
    return false;
}

static void ui_task(void *arg)
{
    gpio_config_t in = {
        .pin_bit_mask = 1ULL << PIN_BUTTON,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
    };
    gpio_config(&in);

    TickType_t last = xTaskGetTickCount();
    int64_t t0 = 0, lockout_until = 0;

    while (1) {
        vTaskDelayUntil(&last, pdMS_TO_TICKS(10));
        bool press = button_pressed_event();
        if (press) ESP_LOGI(TAG, "Button press detected");
        int64_t now = esp_timer_get_time() / 1000;
        int buz = 0;

        switch (g_state) {
        case ST_IDLE:
            if (press) {
                g_peak = 0;
                g_crash = false;
                send_alert("SOS");
                g_state = ST_ALERT;
            } else if (g_crash) {
                g_crash = false;
                if (now >= lockout_until) {
                    t0 = now;
                    ESP_LOGW(TAG, "Crash detected (%.2f g). Press button within %d s to cancel",
                             g_peak, COUNTDOWN_MS / 1000);
                    g_state = ST_COUNTDOWN;
                }
            }
            break;

        case ST_COUNTDOWN:
            g_crash = false;
            buz = ((now - t0) / 100) % 2 == 0;
            if (press) {
                ESP_LOGI(TAG, "Cancelled - driver OK");
                g_peak = 0;
                lockout_until = now + LOCKOUT_MS;
                g_state = ST_IDLE;
            } else if (now - t0 >= COUNTDOWN_MS) {
                send_alert("ACCIDENT");
                g_state = ST_ALERT;
            }
            break;

        case ST_ALERT:
            g_crash = false;
            buz = (now / 500) % 2 == 0;
            if (press) {
                ESP_LOGI(TAG, "Alert cleared");
                g_peak = 0;
                lockout_until = now + LOCKOUT_MS;
                g_state = ST_IDLE;
            }
            break;
        }
        gpio_set_level(PIN_BUZZER, buz);
    }
}

static void overspeed_tick(void)
{
    static int secs = 0;
    static bool latched = false;
    if (g_fix_ok && g_speed > SPEED_LIMIT_KMH) {
        if (++secs >= OVERSPEED_S && !latched) {
            latched = true;
            g_over++;
            ESP_LOGW(TAG, "OVERSPEED #%d (%.0f km/h)", g_over, g_speed);
        }
    } else {
        secs = 0;
        latched = false;
    }
}

void app_main(void)
{
    gpio_config_t bz = {
        .pin_bit_mask = 1ULL << PIN_BUZZER,
        .mode = GPIO_MODE_OUTPUT,
    };
    gpio_config(&bz);
    gpio_set_level(PIN_BUZZER, 0);

    esp_err_t r = nvs_flash_init();
    if (r == ESP_ERR_NVS_NO_FREE_PAGES || r == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        r = nvs_flash_init();
    }
    ESP_ERROR_CHECK(r);

    g_mtx = xSemaphoreCreateMutex();
    g_alertq = xQueueCreate(4, sizeof(alert_t));

    g_mpu_ok = (mpu_init() == ESP_OK);
    if (!g_mpu_ok) {
        ESP_LOGE(TAG, "MPU6050 not found - check SDA=%d SCL=%d wiring", PIN_SDA, PIN_SCL);
    }

    wifi_start();

    if (g_mpu_ok) xTaskCreatePinnedToCore(imu_task, "imu", 4096, NULL, 5, NULL, 1);
    xTaskCreatePinnedToCore(gps_task,   "gps",   4096, NULL, 4, NULL, 1);
    xTaskCreatePinnedToCore(ui_task,    "ui",    4096, NULL, 3, NULL, 1);
    xTaskCreatePinnedToCore(cloud_task, "cloud", 8192, NULL, 2, NULL, 0);

    while (1) {
        vTaskDelay(pdMS_TO_TICKS(1000));
        overspeed_tick();
        gps_t g;
        bool good;
        gps_snapshot(&g, &good);
        ESP_LOGI(TAG, "state=%d |a|=%.2fg lon=%+.2f lat=%+.2f gyro=%.0fdps | GPS %s bytes=%lu nmea=%lu sats=%d hdop=%.1f %.1fkm/h %.6f,%.6f | brk=%d acc=%d cor=%d ovr=%d score=%d | wifi=%d btn=%d",
                 (int)g_state, g_mag, g_lon_g, g_lat_g, g_gyro, good ? "FIX" : "no-fix",
                 (unsigned long)g_gps_bytes, (unsigned long)g_gps_nmea,
                 g.sats, g.hdop, g.speed_kmh, g.lat, g.lon,
                 g_brake, g_accel, g_corner, g_over, driver_score(),
                 (xEventGroupGetBits(g_wifi_ev) & WIFI_UP) ? 1 : 0,
                 gpio_get_level(PIN_BUTTON));
    }
}
