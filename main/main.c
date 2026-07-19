#include <stdio.h>
#include "wifi.h"
#include "uart.h"

#define MEASUREMENT_FREQUENCY 1000
#define MEASUREMENT_MODE 0x02
#define DEVICE_ADDRESS 0x01
#define BAUD_RATE 921600

QueueHandle_t measurement_q;
SemaphoreHandle_t queue_focus_mtx;

void app_main(void)
{

    init(MEASUREMENT_FREQUENCY, MEASUREMENT_MODE, DEVICE_ADDRESS, BAUD_RATE); // initializes UART and sensor

    measurement_q = xQueueCreate(2048, sizeof(measurement_t));
    queue_focus_mtx = xSemaphoreCreateMutex();

    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
      ESP_ERROR_CHECK(nvs_flash_erase());
      ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    ESP_ERROR_CHECK(example_connect()); // to test connecting to WiFi

    // pinned to core 0 (wifi core)
    xTaskCreatePinnedToCore(&ptp_task, "ptp_task", 1024 * 16, NULL, 5, NULL, 0); // wifi task

    // pinned to core 1 so that not blocked by WiFi
    xTaskCreatePinnedToCore(rx_task, "uart_rx_task", 4096, NULL, configMAX_PRIORITIES - 1, NULL, 1);
    xTaskCreatePinnedToCore(consumer_task, "consumer", 4096, NULL, configMAX_PRIORITIES - 3, NULL, 1);


    SEN0586_SendCommand(Start_Measurement, 0);
}
