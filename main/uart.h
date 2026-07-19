#ifndef UART_ASYNC_RXTXTASKS_MAIN_H
#define UART_ASYNC_RXTXTASKS_MAIN_H

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_system.h"
#include "esp_log.h"
#include "driver/uart.h"
#include "string.h"
#include "driver/gpio.h"
#include "SEN0586.h"
#include "esp_timer.h"


extern QueueHandle_t measurement_q;

typedef struct {uint32_t mm;} focus_state_t;
extern SemaphoreHandle_t queue_focus_mtx;

typedef struct {
    int64_t ts_us;
    uint8_t key;
    uint8_t err_code;
    uint32_t distance_mm;
} measurement_t;


int sendData(const char* logName, const uint8_t* data, size_t len);

void consumer_task(void *arg);

void rx_task(void *arg);

void init(uint32_t Measurement_Frequency, uint32_t Measurement_Mode, uint32_t Device_Address, uint32_t Baud_Rate);

void focus_set_distance(uint32_t mm); // called by consumer_task
uint32_t focus_get_distance(void); // called by ptp_task



#endif // UART_ASYNC_RXTXTASKS_MAIN_H