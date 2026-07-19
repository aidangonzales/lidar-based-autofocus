#ifndef WIFI_H
#define WIFI_H

#include <stdint.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "nvs_flash.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "protocol_examples_common.h"
#include "lwip/sockets.h" // for adding TCP sockets later

#include "ptpipdefs.h"
#include "ptpsonycodes.h"

#include "esp_log.h"
#include "esp_wifi.h"


void ptp_task(void *arg);

#endif // WIFI_H



