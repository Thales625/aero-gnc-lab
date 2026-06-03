#include "freertos/FreeRTOS.h" // IWYU pragma: keep
#include "freertos/projdefs.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "driver/gpio.h"
#include <math.h>

// wi-fi
#include <string.h>
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "nvs_flash.h"
#include "lwip/sockets.h"

#include "math_helper.h"
#include "tmtc.h"

#include "mpu6050.h"

#define SDA_GPIO_PIN GPIO_NUM_11
#define SCL_GPIO_PIN GPIO_NUM_10

#define DRONE_WIFI_SSID "Drone_BCUBE"
#define DRONE_WIFI_PASS "12345678"
#define DRONE_MAX_STA_CONN 4
#define DRONE_UDP_PORT 8888

static const char* TAG = "drone";

static mpu6050_dev_t mpu_dev = { 0 };

static vector3f_t accel = { 0 };
static vector3f_t ang_vel = { 0 };

static QueueHandle_t telemetry_queue;
static QueueHandle_t telecommand_queue;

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
    telemetry_payload_t tm_payload;
    telecommand_payload_t tc_payload;

    if (mpu6050_get_motion(&mpu_dev, &accel, &ang_vel) != ESP_OK) {
        ESP_LOGW(TAG, "MPU6050: initial reading failed");
    }

    // frequency
    TickType_t xLastWakeTime = xTaskGetTickCount();
    const TickType_t xFrequency = pdMS_TO_TICKS(100); // ms

    // main loop
    while (1) {
        vTaskDelayUntil(&xLastWakeTime, xFrequency);

        // MPU6050: read data
        if (mpu6050_get_motion(&mpu_dev, &accel, &ang_vel) != ESP_OK) {
            ESP_LOGW(TAG, "MPU6050: read failed");

            accel.x = NAN;
            accel.y = NAN;
            accel.z = NAN;

            ang_vel.x = NAN;
            ang_vel.y = NAN;
            ang_vel.z = NAN;
        }

        // log values
        // ESP_LOGI(TAG, "accel_x: %.2f, accel_y: %.2f, accel_z: %.2f, ang_vel_x: %.2f, ang_vel_y: %.2f, ang_vel_z: %.2f", accel.x, accel.y, accel.z, ang_vel.x, ang_vel.y, ang_vel.z);

        // consume telecommand
        {
            if (xQueueReceive(telecommand_queue, &tc_payload, 0) == pdTRUE) {
                ESP_LOGI(TAG, "RECEIVE TELECOMMAND: %d", tc_payload.id);
            }
        }

        // populate telemetry
        {
            tm_payload.ut = (uint32_t)(esp_timer_get_time() / 1000ULL);
            tm_payload.accel = accel;
            tm_payload.ang_vel = ang_vel;

            if (xQueueSend(telemetry_queue, &tm_payload, 0) != pdTRUE) {
                ESP_LOGW(TAG, "skip sample: telemetry queue is full!");
            }
            // else {
            //     UBaseType_t items_in_queue = uxQueueMessagesWaiting(telemetry_queue);
            //     ESP_LOGI(TAG, "samples in telemetry queue: %d", items_in_queue);
            // }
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
    telemetry_queue = xQueueCreate(16, sizeof(telemetry_payload_t));
    telecommand_queue = xQueueCreate(16, sizeof(telecommand_payload_t));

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

    // I2C initialization
    {
        if (i2cdev_init() != ESP_OK) {
            ESP_LOGE(TAG, "I2C failed to init");
            return;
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
        if (mpu6050_init(&mpu_dev) || mpu6050_set_full_scale_gyro_range(&mpu_dev, MPU6050_GYRO_RANGE_500) || mpu6050_set_full_scale_accel_range(&mpu_dev, MPU6050_ACCEL_RANGE_4)) {
            ESP_LOGE(TAG, "MPU6050 failed to init");
            return;
        }
        ESP_LOGI(TAG, "MPU6050 initialized");
    }

    // create tasks
    xTaskCreate(drone_task, "drone_task", 4096, NULL, 10, NULL);
    xTaskCreate(wifi_rx_task, "wifi_rx_task", 4096, NULL, 8, NULL);
    xTaskCreate(wifi_tx_task, "wifi_tx_task", 4096, NULL, 6, NULL);
}