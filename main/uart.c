/* UART asynchronous example, that uses separate RX and TX tasks

   This example code is in the Public Domain (or CC0 licensed, at your option.)

   Unless required by applicable law or agreed to in writing, this
   software is distributed on an "AS IS" BASIS, WITHOUT WARRANTIES OR
   CONDITIONS OF ANY KIND, either express or implied.
*/
// #include "freertos/FreeRTOS.h"
// #include "freertos/task.h"
// #include "esp_system.h"
// #include "esp_log.h"
// #include "driver/uart.h"
// #include "string.h"
// #include "driver/gpio.h"
// #include "SEN0586.h"
// #include "esp_timer.h"

#include "uart.h"

#define RX_BUF_SIZE 4096
#define UART_QUEUE_LEN 20

static QueueHandle_t uart_evt_queue;
static focus_state_t queue_focus;

//#define TXD_PIN (CONFIG_EXAMPLE_UART_TXD)
//#define RXD_PIN (CONFIG_EXAMPLE_UART_RXD)

#define TXD_PIN 17
#define RXD_PIN 16

#define INIT_BAUD_RATE 115200

#define MEASUREMENT_FREQUENCY 1000
#define MEASUREMENT_MODE 0x02
#define DEVICE_ADDRESS 0x01
#define BAUD_RATE 921600

void init(uint32_t Measurement_Frequency, uint32_t Measurement_Mode, uint32_t Device_Address, uint32_t Baud_Rate)
{
    const uart_config_t uart_config_init = {
        .baud_rate = INIT_BAUD_RATE,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    // We won't use a buffer for sending data.
    uart_driver_install(UART_NUM_2, RX_BUF_SIZE, 0, UART_QUEUE_LEN, &uart_evt_queue, 0);
    uart_param_config(UART_NUM_2, &uart_config_init);
    uart_set_pin(UART_NUM_2, TXD_PIN, RXD_PIN, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);


    // SEN0586_Init(Measurement_Frequency, Measurement_Mode, Device_Address, Baud_Rate);
    
    uart_wait_tx_done(UART_NUM_2, pdMS_TO_TICKS(100));
    vTaskDelay(pdMS_TO_TICKS(50));
    uart_set_baudrate(UART_NUM_2, Baud_Rate);

    // // save settings
    // if (SEN0586_SendCommand(Save_Settings, 0) != SEN_OK) {
    //     // return SEN_ERROR;
    // }
    // // (maybe check that all of the settings were saved?)

    vTaskDelay(pdMS_TO_TICKS(500)); // wait for the sensor to initialize
}

int sendData(const char* logName, const uint8_t* data, size_t len)
{
    const int txBytes = uart_write_bytes(UART_NUM_2, data, len);
    //ESP_LOGI(logName, "Wrote %d bytes", txBytes);
    return txBytes;
}

// tx task not needed for now. If I want to stop the measurements, then useful later
// static void tx_task(void *arg)
// {
//     static const char *TX_TASK_TAG = "TX_TASK";
//     esp_log_level_set(TX_TASK_TAG, ESP_LOG_INFO);
//     while (1) {
//         sendData(TX_TASK_TAG, "Hello world");
//         vTaskDelay(2000 / portTICK_PERIOD_MS);
//     }
// }


// old rx_task
/*
static void rx_task(void *arg)
{
    static const char *RX_TASK_TAG = "RX_TASK";
    esp_log_level_set(RX_TASK_TAG, ESP_LOG_INFO);
    uint8_t* data = (uint8_t*) malloc(RX_BUF_SIZE + 1);
    while (1) {
        const int rxBytes = uart_read_bytes(UART_NUM_2, data, RX_BUF_SIZE, 1000 / portTICK_PERIOD_MS);
        if (rxBytes > 0) {
            data[rxBytes] = 0;
            ESP_LOGI(RX_TASK_TAG, "Read %d bytes: '%s'", rxBytes, data);
            ESP_LOG_BUFFER_HEXDUMP(RX_TASK_TAG, data, rxBytes, ESP_LOG_INFO);
        }
    }
    free(data);
}
*/


void rx_task(void *arg)
{
    static const char *TAG = "RX_TASK";
    sen_parser_t parser;
    SEN0586_ParserReset(&parser);

    uint8_t chunk[256];
    uint8_t payload[64];
    uint8_t key;
    size_t len;
    uart_event_t event;

    uint32_t crc_errs = 0, ovf = 0;

    while (1) {
        // if no event, wait indefinitely
        if (!xQueueReceive(uart_evt_queue, &event, portMAX_DELAY)) continue;

        switch (event.type) {
            case UART_DATA: {
                int n;
                // drain everything the driver has buffered
                do {
                    n = uart_read_bytes(UART_NUM_2, chunk, sizeof(chunk), 0);
                    for (int i = 0; i < n; i++) {
                        if (SEN0586_ParserFeed(&parser, chunk[i], &key, payload, &len)) {

                            // temporary just to see payload format
                            // ESP_LOGI(TAG, "key=0x%02X, len=%u", key, (unsigned)len);
                            // ESP_LOG_BUFFER_HEXDUMP(TAG, payload, len, ESP_LOG_INFO);

                            // decode by the key
                            int now = esp_timer_get_time();
                            if (key == High_Speed_Measurement_Data_Return && len == 40) {
                                for (size_t s = 0; s < len; s += 4) {
                                    measurement_t m = {
                                        .ts_us = now,
                                        .key = key,
                                        .err_code = payload[s + 0],
                                        .distance_mm = ((uint32_t)payload[s + 1] << 16)
                                                        | ((uint32_t)payload[s + 2] << 8)
                                                        | (uint32_t)payload[s + 3],
                                        
                                    };
                                    // don't process here, add to a queue so the UART task stays responsive
                                    xQueueSend(measurement_q, &m, 0);
                                }
                            }
                        } 
                        // don't work try something else
                        /*else if (parser.state == PS_WAIT_HEADER && parser.payload_idx == 0) {
                            crc_errs++;
                        }
                            */
                    }
                } while (n == sizeof(chunk));
                break;
            }

            case UART_FIFO_OVF:
            case UART_BUFFER_FULL:
                ovf++;
                uart_flush_input(UART_NUM_2);
                xQueueReset(uart_evt_queue);
                ESP_LOGW(TAG, "overflow! count=%lu", (unsigned long)ovf);
                break;
            
            default:
            break;
        }
    }
}



// currently using a sliding window average. Consider using median filter and EMA (exponential moving average) instead
#define WINDOW_SIZE 25

typedef struct {
    uint32_t buf[WINDOW_SIZE];
    uint32_t sum;
    size_t head;
    size_t count;
} sliding_avg_t;

void sliding_avg_init(sliding_avg_t *avg) {
    memset(avg, 0, sizeof(*avg));
}

uint32_t sliding_avg_feed(sliding_avg_t *avg, uint32_t value) {
    // subtract oldest value before overwriting it
    avg->sum -= avg->buf[avg->head];
    // write new value
    avg->buf[avg->head] = value;
    avg->sum += value;
    // advance head
    avg->head = (avg->head + 1) % WINDOW_SIZE;
    if (avg->count < WINDOW_SIZE) avg->count++;
    return avg->sum / avg->count;
}



// called by consumer_task
void focus_set_distance(uint32_t mm) {
    xSemaphoreTake(queue_focus_mtx, portMAX_DELAY);
    queue_focus = (focus_state_t){ mm };
    xSemaphoreGive(queue_focus_mtx);
}

// called by ptp_task
uint32_t focus_get_distance(void) {
    focus_state_t temp;
    xSemaphoreTake(queue_focus_mtx, portMAX_DELAY);
    temp = queue_focus;
    xSemaphoreGive(queue_focus_mtx);
    return temp.mm;
}



void consumer_task(void *arg)
{
    sliding_avg_t avg;
    sliding_avg_init(&avg);
    measurement_t m;
    int64_t last_log = 0;
    uint32_t count = 0;
    while (1) {
        if (xQueueReceive(measurement_q, &m, portMAX_DELAY)) {
            if (m.err_code != 0x00) continue; // ignore errors for now

            uint32_t smoothed = sliding_avg_feed(&avg, m.distance_mm);
            count++;
            int64_t now = esp_timer_get_time();

            focus_set_distance(smoothed);


            if (now - last_log > 1000000) { // once per second
                //ESP_LOGI("MEAS", "%lu samples/s, last = %lu mm, err = %lu, smoothed = %lu mm", (unsigned long)count, (unsigned long)m.distance_mm, (unsigned long)m.err_code, (unsigned long)smoothed);
                count = 0;
                last_log = now;
            }
        }
    }
}

// void app_main(void)
// {

//     init(MEASUREMENT_FREQUENCY, MEASUREMENT_MODE, DEVICE_ADDRESS, BAUD_RATE); // initializes UART and sensor

//     measurement_q = xQueueCreate(2048, sizeof(measurement_t));


//     // not currently using a tx task, but could be useful later if I want to stop the measurements
//     //xTaskCreate(tx_task, "uart_tx_task", CONFIG_EXAMPLE_TASK_STACK_SIZE, NULL, configMAX_PRIORITIES - 2, NULL);

//     // pinned to core 1 so that not blocked by WiFi
//     xTaskCreatePinnedToCore(rx_task, "uart_rx_task", 4096, NULL, configMAX_PRIORITIES - 1, NULL, 1);
//     xTaskCreatePinnedToCore(consumer_task, "consumer", 4096, NULL, configMAX_PRIORITIES - 3, NULL, 1);

//     SEN0586_SendCommand(Start_Measurement, 0);

// }
