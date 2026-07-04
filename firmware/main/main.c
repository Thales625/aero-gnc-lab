#include "freertos/FreeRTOS.h" // IWYU pragma: keep
#include "freertos/projdefs.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "driver/gpio.h"

// wi-fi
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "kalman.h"
#include "nvs_flash.h"
#include "lwip/sockets.h"

#include "math_helper.h"
#include "flight_logic.h"
#include "tmtc.h"

#include "mpu6050.h"
#include <stdint.h>

#define LED_BLUE_PIN  GPIO_NUM_7
#define LED_RED_PIN   GPIO_NUM_8
#define LED_GREEN_PIN GPIO_NUM_9

#define SDA_GPIO_PIN GPIO_NUM_11
#define SCL_GPIO_PIN GPIO_NUM_10

#define DRONE_WIFI_SSID "Drone_BCUBE"
#define DRONE_WIFI_PASS "12345678"
#define DRONE_MAX_STA_CONN 1
#define DRONE_UDP_PORT 8888

#define TELEMETRY_SAMPLING 5

#define DEBUG

static const char* TAG = "drone";

static const TickType_t drone_interval = pdMS_TO_TICKS(5); // 5ms = 200Hz

static mpu6050_dev_t mpu_dev = { 0 };

static QueueHandle_t telemetry_queue;
static QueueHandle_t telecommand_queue;

static void blink(uint32_t duration, bool red, bool green, bool blue) {
    gpio_set_level(LED_BLUE_PIN, blue);
    gpio_set_level(LED_RED_PIN, red);
    gpio_set_level(LED_GREEN_PIN, green);
    vTaskDelay(pdMS_TO_TICKS(duration));
    gpio_set_level(LED_BLUE_PIN, 0);
    gpio_set_level(LED_RED_PIN, 0);
    gpio_set_level(LED_GREEN_PIN, 0);
}

static void drone_abort(uint32_t code) {
    // set safe state
    gpio_set_level(LED_BLUE_PIN, 0);
    gpio_set_level(LED_RED_PIN, 0);
    gpio_set_level(LED_GREEN_PIN, 0);

    // log
    ESP_LOGW(TAG, "ABORT! code: %d", code);

    // abort loop
    while (1) {
        for (uint32_t i=0; i<code; i++) {
            blink(150, 1, 0, 0);
            vTaskDelay(pdMS_TO_TICKS(150));
        }
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}

static void wifi_init_softap(void) {
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_ap();

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));

    wifi_config_t wifi_config = {
        .ap = {
            .ssid = DRONE_WIFI_SSID,
            .ssid_len = strlen(DRONE_WIFI_SSID),
            .channel = 1,
            .password = DRONE_WIFI_PASS,
            .max_connection = DRONE_MAX_STA_CONN,
            .authmode = WIFI_AUTH_WPA_WPA2_PSK,
        },
    };
    if (strlen(DRONE_WIFI_PASS) == 0) {
        wifi_config.ap.authmode = WIFI_AUTH_OPEN;
    }

    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_AP));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &wifi_config));
    ESP_ERROR_CHECK(esp_wifi_start());

    ESP_LOGI(TAG, "Wi-Fi AP initialized. SSID:%s password:%s IP: 192.168.4.1", DRONE_WIFI_SSID, DRONE_WIFI_PASS);
}

static void drone_task(void *arg) {
    // flight logic
    static flight_logic_t flight_logic;
    flight_logic_init(&flight_logic);

    // telemetry
    telecommand_payload_t tc_payload;
    telemetry_payload_t tm_payload;
    uint32_t tm_counter = 0;

    // mpu6050 bias calibration
    {
        ESP_LOGI(TAG, "Calibrating MPU6050...");
        vector3f_t acc_sum = { 0.0f, 0.0f, 0.0f };
        vector3f_t gyro_sum = { 0.0f, 0.0f, 0.0f };
        uint32_t samples = 200;

        vector3f_t acc_raw, gyro_raw;

        for (uint32_t i=0; i<samples; i++) {
            ESP_LOGI(TAG, "Calibrating (%d/%d)", i+1, samples);

            vTaskDelay(pdMS_TO_TICKS(10));

            if (mpu6050_get_motion(&mpu_dev, &acc_raw, &gyro_raw) != ESP_OK) {
                i--;
                continue;
            }

            acc_sum = vector3f_add(&acc_sum, &acc_raw);
            gyro_sum = vector3f_add(&gyro_sum, &gyro_raw);
        }

        float inv_samples = 1.0f / (float)samples;
        vector3f_t acc_mean = vector3f_scale(&acc_sum, inv_samples);
        vector3f_t gyro_mean = vector3f_scale(&gyro_sum, inv_samples);
        // vector3f_t acc_mean = {acc_sum.x * inv_samples, acc_sum.y * inv_samples, acc_sum.z * inv_samples};
        // vector3f_t gyro_mean = {gyro_sum.x * inv_samples, gyro_sum.y * inv_samples, gyro_sum.z * inv_samples};

        kalman_static_calibrate(&flight_logic.state.kalman, &acc_mean, &gyro_mean);
    }

    // main loop
    TickType_t xLastWakeTime = xTaskGetTickCount();
    while (1) {
        vTaskDelayUntil(&xLastWakeTime, drone_interval);

        // update ut
        flight_logic.state.ut = (uint32_t)(esp_timer_get_time() / 1000ULL);

        // MPU6050: read data
        if (mpu6050_get_motion(&mpu_dev, &flight_logic.state.accel, &flight_logic.state.ang_vel) != ESP_OK) {
            ESP_LOGE(TAG, "MPU6050: read failed");
            drone_abort(4); // TODO: auto-land
        }

        // log values
        // ESP_LOGI(TAG, "accel_x: %.2f, accel_y: %.2f, accel_z: %.2f, ang_vel_x: %.2f, ang_vel_y: %.2f, ang_vel_z: %.2f", accel.x, accel.y, accel.z, ang_vel.x, ang_vel.y, ang_vel.z);

        // consume telecommand
        {
            if (xQueueReceive(telecommand_queue, &tc_payload, 0) == pdTRUE) {
                switch (tc_payload.id) {
                    case TC_DISARM:
                        if (tc_payload.param == TELECOMMAND_MAGIC) {
                            flight_logic.armed = 0;
                        }
                        break;
                    case TC_ARM:
                        if (tc_payload.param == TELECOMMAND_MAGIC) {
                            flight_logic.armed = 1;
                        }
                        break;
                    case TC_SET_TARGET_PITCH_VEL: // target pitch vel
                        flight_logic.state.controller.target_state[10] = tc_payload.param/FIXED_POINT_SCALE;
                        break;
                    case TC_SET_TARGET_ROLL_VEL: // target roll vel
                        flight_logic.state.controller.target_state[9] = tc_payload.param/FIXED_POINT_SCALE;
                        break;
                    case TC_SET_TARGET_YAW_VEL: // target yaw vel
                        flight_logic.state.controller.target_state[8] = tc_payload.param/FIXED_POINT_SCALE;
                        break;
                    case TC_SET_TARGET_THRUST: // thrust
                        // flight_logic.state.target_thrust = tc_payload.param/FIXED_POINT_SCALE;
                        break;
                    default:
                        break;
                }
            }
        }

        // update flight logic
        {
            flight_logic_update(&flight_logic);
        }

        // populate telemetry
        if (tm_counter++ >= TELEMETRY_SAMPLING) {
            tm_counter = 0;

            vector3f_t pos = {
                .x = flight_logic.state.kalman.state[0],
                .y = flight_logic.state.kalman.state[1],
                .z = flight_logic.state.kalman.state[2]
            };

            vector3f_t target_ang_vel = {
                .x = flight_logic.state.controller.roll_torque,
                .y = flight_logic.state.controller.pitch_torque,
                .z = flight_logic.state.controller.yaw_torque
            };

            tm_payload.ut = (uint32_t)(esp_timer_get_time() / 1000ULL);
            tm_payload.accel = flight_logic.state.accel;
            tm_payload.ang_vel = flight_logic.state.ang_vel;
            tm_payload.position = pos;
            tm_payload.phase = (uint8_t)flight_logic.state.phase;

            tm_payload.target_thrust = flight_logic.state.controller.thrust;
            tm_payload.target_ang_vel = target_ang_vel;

            xQueueOverwrite(telemetry_queue, &tm_payload);
        }
    }
    vTaskDelete(NULL);
}

void wifi_tx_task(void *arg) {
    telemetry_packet_t tm_packet;
    telemetry_payload_t tm_payload;

    tm_packet.magic = TELEMETRY_MAGIC;

    int sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_IP);

    if (sock < 0) {
        ESP_LOGE(TAG, "socket creation failed");
        vTaskDelete(NULL);
        return;
    }

    // enable broadcast
    int broadcast_enable = 1;
    setsockopt(sock, SOL_SOCKET, SO_BROADCAST, &broadcast_enable, sizeof(broadcast_enable));

    struct sockaddr_in broadcast_addr = {
        .sin_family = AF_INET,
        .sin_port = htons(DRONE_UDP_PORT),
        .sin_addr.s_addr = inet_addr("192.168.4.255")
    };

    ESP_LOGI(TAG, "TX task started (broadcast mode)");

    while (1) {
        if (xQueueReceive(telemetry_queue, &tm_payload, portMAX_DELAY) != pdTRUE) {
            continue;
        }

        tm_packet.payload = tm_payload;

        int ret = sendto(sock, &tm_packet, sizeof(tm_packet), 0, (struct sockaddr *)&broadcast_addr, sizeof(broadcast_addr));

        if (ret < 0) {
            ESP_LOGW(TAG, "sendto failed errno=%d", errno);
        }
    }
}

void wifi_rx_task(void *arg) {
    telecommand_packet_t tc_packet;

    struct sockaddr_in bind_addr = {
        .sin_family = AF_INET,
        .sin_addr.s_addr = htonl(INADDR_ANY),
        .sin_port = htons(DRONE_UDP_PORT)
    };

    int sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_IP);
    if (sock < 0) {
        ESP_LOGE(TAG, "socket creation failed");
        vTaskDelete(NULL);
        return;
    }

    if (bind(sock, (struct sockaddr *)&bind_addr, sizeof(bind_addr)) < 0) {
        ESP_LOGE(TAG, "bind failed");
        close(sock);
        vTaskDelete(NULL);
        return;
    }

    ESP_LOGI(TAG, "RX listening on UDP port: %d", DRONE_UDP_PORT);

    struct sockaddr_storage source_addr;
    socklen_t source_len;

    while (1) {
        source_len = sizeof(source_addr);

        int len = recvfrom(sock, &tc_packet, sizeof(tc_packet), 0, (struct sockaddr *)&source_addr, &source_len);

        if (len < 0) {
            ESP_LOGE(TAG, "recvfrom failed: errno=%d", errno);
            continue;
        }

        if (len != sizeof(tc_packet)) {
            ESP_LOGW(TAG, "invalid telecommand size");
            continue;
        }

        if (tc_packet.magic != TELECOMMAND_MAGIC) {
            ESP_LOGW(TAG, "invalid telecommand magic");
            continue;
        }

        if (xQueueSend(telecommand_queue, &tc_packet.payload, 0) != pdTRUE) {
            ESP_LOGW(TAG, "telecommand queue full");
        }
    }
}

void app_main(void) {
    // create queues
    telemetry_queue = xQueueCreate(1, sizeof(telemetry_payload_t)); // mailbox
    telecommand_queue = xQueueCreate(8, sizeof(telecommand_payload_t));

    #ifndef DEBUG
    // NVS initialization (required for wi-fi)
    {
        esp_err_t ret = nvs_flash_init();
        if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
            ESP_ERROR_CHECK(nvs_flash_erase());
            ret = nvs_flash_init();
        }

        ESP_ERROR_CHECK(ret);

        wifi_init_softap();
    }
    #endif

    // GPIO configuration
    {
        gpio_config_t out_conf = {
            .pin_bit_mask = (1ULL << LED_BLUE_PIN) |
                            (1ULL << LED_RED_PIN) |
                            (1ULL << LED_GREEN_PIN),
            .mode = GPIO_MODE_OUTPUT,
            .pull_up_en = GPIO_PULLUP_DISABLE,
            .pull_down_en = GPIO_PULLDOWN_DISABLE,
            .intr_type = GPIO_INTR_DISABLE
        };

        if(gpio_config(&out_conf) != ESP_OK) {
            ESP_LOGE(TAG, "GPIO failed to init");
            drone_abort(1);
        }
        ESP_LOGI(TAG, "GPIO initialized");

        // set default value
        gpio_set_level(LED_BLUE_PIN, 0);
        gpio_set_level(LED_RED_PIN, 0);
        gpio_set_level(LED_GREEN_PIN, 0);
    }

    // I2C initialization
    {
        if (i2cdev_init() != ESP_OK) {
            ESP_LOGE(TAG, "I2C failed to init");
            drone_abort(2);
        }
        ESP_LOGI(TAG, "I2C initialized");
        vTaskDelay(pdMS_TO_TICKS(100));
    }

    // MPU6050 initialization
    {
        mpu6050_init_desc(
            &mpu_dev,
            MPU6050_I2C_ADDRESS_LOW,
            I2C_NUM_0,
            SDA_GPIO_PIN,
            SCL_GPIO_PIN
        );
        vTaskDelay(pdMS_TO_TICKS(200));
        if (mpu6050_init(&mpu_dev) || mpu6050_set_full_scale_gyro_range(&mpu_dev, MPU6050_GYRO_RANGE_250) || mpu6050_set_full_scale_accel_range(&mpu_dev, MPU6050_ACCEL_RANGE_4) || mpu6050_set_dlpf_mode(&mpu_dev, MPU6050_DLPF_3)) {
            ESP_LOGE(TAG, "MPU6050 failed to init");
            drone_abort(3);
        }
        ESP_LOGI(TAG, "MPU6050 initialized");
    }

    // init indication
    blink(1000, 0, 1, 0);

    // create tasks
    xTaskCreate(drone_task, "drone_task", 8192, NULL, 10, NULL);
    #ifndef DEBUG
    xTaskCreate(wifi_rx_task, "wifi_rx_task", 4096, NULL, 8, NULL);
    xTaskCreate(wifi_tx_task, "wifi_tx_task", 4096, NULL, 6, NULL);
    #endif
}