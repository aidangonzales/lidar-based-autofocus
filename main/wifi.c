// #include "freertos/FreeRTOS.h"
// #include "freertos/task.h"
// #include "esp_log.h"
// #include "nvs_flash.h"
// #include "esp_event.h"
// #include "esp_netif.h"
// #include "protocol_examples_common.h"
// #include "lwip/sockets.h" // for adding TCP sockets later

// #include "ptpipdefs.h"
// #include "ptpsonycodes.h"

// #include "esp_log.h"
// #include "esp_wifi.h"

#include "wifi.h"
#include "uart.h"

#define WIFI_SSID "DIRECT-foU1:ILCE-6700"
#define WIFI_PASSWORD "gorrcS1d"

#define IP_ADDRESS "192.168.122.1"
#define PORT PTP_OVER_IP_PORT


#define MM28_DEADBAND 2

// distances for 28mm
#define MM28_PERC0 160 // mm
#define MM28_PERC10 180 // mm
#define MM28_PERC20 210 // mm
#define MM28_PERC30 250 // mm
#define MM28_PERC40 310 // mm
#define MM28_PERC50 390 // mm
#define MM28_PERC60 470 // mm
#define MM28_PERC70 710 // mm
#define MM28_PERC77 1000 // mm
#define MM28_PERC80 1170 // mm
#define MM28_PERC90 3500 // mm
#define MM28_PERC92 5000 // mm
#define MM28_PERC100 20000 // mm

typedef struct {
  uint8_t pct;
  uint16_t mm;
} focus_point_t;

static const focus_point_t mm28_table[] = {
  {0, 160}, {10, 180}, {20, 210}, {30, 250}, {40, 310}, {50, 390}, {60, 470}, 
  {70, 710}, {77, 1000}, {80, 1170}, {90, 3500}, {92, 5000}
};
#define SNAP_MM 20000 // ~20m hyperfocal at f/2 -> snap to infinity

// focus mechanisms move linearly in diopters (1/distance), not in distance
uint8_t dist_to_pct(uint16_t mm) {
  int n = sizeof(mm28_table)/sizeof(mm28_table[0]);
  if (mm <= mm28_table[0].mm) return 0; // closer than near limit -> 0
  if (mm >= SNAP_MM) return 100; // past hyperfocal -> infinity
  for (int i = 1; i < n; i++) {
    if (mm <= mm28_table[i].mm) {
      // interpolate vs diopter
      float d = 1.0f/mm; // diopter of LiDAR reading
      float d0 = 1.0f/mm28_table[i-1].mm; // diopter of lower bracket point
      float d1 = 1.0f/mm28_table[i].mm; // diopter of upper bracket point
      float t = (d - d0) / (d1 - d0); // calculate position within the segment (between 0 and 1)
      return mm28_table[i-1].pct + (uint8_t)(t*(mm28_table[i].pct - mm28_table[i-1].pct) + 0.5f); // multiply t by difference in two steps, then round
    }
  }
  return 100;
}




static const char *TAG = "ptp_task";


static uint32_t transaction_id = 1;

static void send_oper_req(int sock, uint16_t op_code, uint32_t *params, uint8_t params_cnt, const void *data, uint32_t data_len) { //int32_t has_data_phase) {
  uint8_t buf[32] = {0};
  uint32_t len = 18 + (params_cnt * 4);
  uint32_t pkt_type = PTP_PKTTYPE_OPERREQ;
  //uint32_t data_phase = (has_data_phase >= 0) ? 1 : 0;
  uint32_t data_phase = (data_len > 0) ? 2 : 1; // 2 = data out, 1 = none/in
  uint32_t tid = transaction_id++;

  memcpy(buf, &len, 4);
  memcpy(buf + 4, &pkt_type, 4);
  memcpy(buf + 8, &data_phase, 4);
  memcpy(buf + 12, &op_code, 2);
  memcpy(buf + 14, &tid, 4);
  for (int i = 0; i < params_cnt; i++) {
    memcpy(buf + 18 + (i * 4), &params[i], 4);
  }

  send(sock, buf, len, 0);

  // data phase
  if (data_len > 0) {
    // STARTDATA: header(8) + tid(4) + total_len_64(8) = 20 bytes
    uint8_t sd[20] = {0};
    uint32_t sd_len = 20;
    uint32_t sd_type = PTP_PKTTYPE_STARTDATA;
    uint64_t total = data_len;
    memcpy(sd, &sd_len, 4);
    memcpy(sd + 4, &sd_type, 4);
    memcpy(sd + 8, &tid, 4);
    memcpy(sd + 12, &total, 8);
    send(sock, sd, sd_len, 0);

    // ENDDATA: header(8) + tid(4) + payload
    uint8_t ed[12 + 64] = {0}; // 64 is plenty for any property value
    uint32_t ed_len = 12 + data_len;
    uint32_t ed_type = PTP_PKTTYPE_ENDDATA;
    memcpy(ed, &ed_len, 4);
    memcpy(ed + 4, &ed_type, 4);
    memcpy(ed + 8, &tid, 4);
    memcpy(ed + 12, data, data_len);
    send(sock, ed, ed_len, 0);
  }
}


static int recv_exact(int sock, void *buf, int len) {
  int total = 0;
  while (total < len) {
    int n = recv(sock, (uint8_t*)buf + total, len - total, 0);
    if (n <= 0) return n;
    total += n;
  }
  return total;
}

static int recv_ptpip(int sock, uint8_t *buf, int bufsize) {
  if (recv_exact(sock, buf, 4) <= 0) return -1;
  uint32_t pkt_len;
  memcpy(&pkt_len, buf, 4);
  if (pkt_len < 8 || pkt_len > (uint32_t)bufsize) {
    ESP_LOGE(TAG, "bogus pkt_len=%lu", pkt_len);
    return -1;
  }
  if (recv_exact(sock, buf + 4, pkt_len - 4) <= 0) return -1;
  return (int)pkt_len;
}


// steps focus
void step_focus(int sock, void *buf, int bufsize, int16_t step) {
  uint32_t mf_params[1] = { SONYALPHA_PROPCODE_ManualFocusStep };
  send_oper_req(sock, SONYALPHA_OPCODE_SetControlDeviceB, mf_params, 1, &step, sizeof(step));

  while (1) {
    int n = recv_ptpip(sock, buf, (uint32_t)bufsize);
    if (n <= 0) break;
    ptpip_pkthdr_t *h = (ptpip_pkthdr_t*)buf;
    if (h->pkt_type == PTP_PKTTYPE_OPERRESP) {
      ESP_LOGI(TAG, "focus step resp=0x%04X", ((ptpip_pkt_operresp_t*)buf)->resp_code);
      break;
    }
  }
}

// size of a scalar PTP datatype, 0 = non-scalar (str/array)
static int dtc_size(uint16_t dt) {
  switch (dt) {
    case 0x1: case 0x2: return 1; // INT8/UINT8
    case 0x3: case 0x4: return 2; // INT16/UINT16
    case 0x5: case 0x6: return 4; // INT32/UINT32
    case 0x7: case 0x8: return 8; // INT64/UINT64
    case 0x9: case 0xA: return 16; // INT128/UINT128
    default: return 0;
  }
}

// bytes consumed by one DPV value of datatype dt
static uint32_t dpv_len(const uint8_t *p, uint16_t dt) {
  if (dt == 0xFFFF) return 1 + 2 * p[0];  // string: nchars + UTF16
  if (dt & 0x4000) {
    uint32_t n;
    memcpy(&n, p, 4);                     // array
    return 4 + n * dtc_size(dt & 0xFF);
  }
  return dtc_size(dt);
}


// can't just read focus distance
//have to read all device prop data and pick focus distance out of that
uint8_t read_mf_dist(int sock) {
  send_oper_req(sock, SONYALPHA_OPCODE_GetAllDevicePropData, NULL, 0, NULL, 0);

  static uint8_t blob[16384];
  static uint8_t pkt[16384];
  uint32_t blen = 0;

  // expect: STARTDATA, DATA (or just DATA), ENDDATA, OPERRESP
  while (1) {
    int n = recv_ptpip(sock, pkt, sizeof(pkt));
    if (n <= 0) break;
    ptpip_pkthdr_t *h = (ptpip_pkthdr_t*)pkt;

    if (h->pkt_type == PTP_PKTTYPE_DATA || h->pkt_type == PTP_PKTTYPE_ENDDATA) {
      int plen = n - 12;
      if (plen > 0 && blen + plen <= sizeof(blob)) {
        memcpy(blob + blen, pkt + 12, plen);
        blen += plen;
      }
    } else if (h->pkt_type == PTP_PKTTYPE_OPERRESP) {
      break;
    }
  }

  uint32_t off = 8; // count(4) + reserved(4)
  while (off + 6 <= blen) {
    uint16_t code, dt;
    memcpy(&code, blob + off, 2);
    memcpy(&dt, blob + off + 2, 2);
    off += 6;                         // code,dt,getset,isEnabled
    off += dpv_len(blob + off, dt);   // default value
    uint32_t cur = off;
    off += dpv_len(blob + off, dt);
    if (off < blen) {
      uint8_t form = blob[off++];
      if (form == 1) {
        for (int k = 0; k < 3; k++) off += dpv_len(blob + off, dt);
      } else if (form == 2) {
        uint16_t c;
        memcpy(&c, blob + off, 2);
        off += 2;
        for (int k = 0; k < c; k++) off += dpv_len(blob + off, dt);
        // newer Sony bodies append a secondary enum list 
        // (from libgphoto camlibs/ptp2/ptp.c 
        // and _ptp_sony_getalldevicepropdesc 
        // and ptp_generic_getdevicepropdesc)
        if (off + 2 <= blen) {
          uint16_t c2;
          memcpy(&c2, blob + off, 2);
          if (c2 < 0x200) {
            off += 2;
            for (int k = 0; k < c2; k++) off += dpv_len(blob + off, dt);
          }
        }
      }

    }

    if (code == SONYALPHA_PROPCODE_ManualFocusDist) return blob[cur];
  }
  return 0xFF;
}



void ptp_task(void *arg) {
  int sock_main = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
  int sock_event = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);

  // make sure socket creation succeeded
  if (sock_main < 0 || sock_event < 0) {
    ESP_LOGE(TAG, "failed to create sockets: sock_main=%d sock_event=%d errno=%d", sock_main, sock_event, errno);
    vTaskDelete(NULL);
    return;
  }

  struct sockaddr_in cam_addr = {
    .sin_family = AF_INET,
    .sin_port = htons(PORT),
    .sin_addr.s_addr = inet_addr(IP_ADDRESS),
  };

  

  struct timeval timeout = { .tv_sec = 30, .tv_usec = 0 };
  setsockopt(sock_main, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout));
  setsockopt(sock_event, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout));


  // handshake steps:
  uint8_t guid[16] = {0};
  uint8_t mac[6];
  esp_wifi_get_mac(WIFI_IF_STA, mac);

  // format GUID as hex string matching Alpha Fairy's generate_guid
  char guid_str[33] = {0};
  sprintf(guid_str, "%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x", 
    mac[0], mac[1], mac[2], mac[3], mac[4], mac[5],
    mac[0], mac[1], mac[2], mac[3], mac[4], mac[5],
    mac[0], mac[1], mac[2], mac[3]);

  memcpy(guid, guid_str, 16); // set first 6 bytes to MAC address

  // build name as UTF-16
  const char *name = "ESP32-LiDAR";
  uint8_t outbuf[256] = {0};
  uint32_t pkt_type = PTP_PKTTYPE_INITCMDREQ;
  memcpy(outbuf + 4, &pkt_type, 4);
  memcpy(outbuf + 8, guid, 16);

  uint32_t len = 8 + 16;
  // copy name as UTF-16
  for (int i = 0; name[i]; i++) {
    outbuf[len++] = name[i];
    outbuf[len++] = 0;
  }

  // null terminator
  outbuf[len++] = 0;
  outbuf[len++] = 0;

  // version field (added)
  uint32_t version = 0x00010000;
  memcpy(outbuf + len, &version, 4);
  len += 4;
  memcpy(outbuf, &len, 4);

  // connect and send back to back to satisfy camera timings
  int r1 = connect(sock_main, (struct sockaddr*)&cam_addr, sizeof(cam_addr));
  int r2 = connect(sock_event, (struct sockaddr*)&cam_addr, sizeof(cam_addr));

  //check r1 and r2 are 0
  if (r1 != 0 || r2 != 0) {
    ESP_LOGE(TAG, "failed to connect: r1=%d r2=%d errno=%d", r1, r2, errno);
    close(sock_main);
    close(sock_event);
    vTaskDelete(NULL);
    return;
  }
  ESP_LOGI(TAG, "both sockets connected");

  send(sock_main, outbuf, len, 0);

  // recieve Init command Ack
  uint8_t ack_buf[512] = {0};
  recv_ptpip(sock_main, ack_buf, sizeof(ack_buf));

  ptpip_pkthdr_t *hdr = (ptpip_pkthdr_t*)ack_buf;
  if (hdr->pkt_type == PTP_PKTTYPE_INITFAILED) {
    ESP_LOGE(TAG, "camera rejected connection");
    close(sock_main);
    close(sock_event);
    vTaskDelete(NULL);
    return;
  }

  // save conn_id from byte offset 8
  uint32_t conn_id = *(uint32_t*)(ack_buf + 8);
  ESP_LOGI(TAG, "conn_id: 0x%08lX", conn_id);


  // send init event request on sock_event
  ptpip_pkt_eventreq_t evtreq = {0};
  evtreq.header.length = sizeof(evtreq);
  evtreq.header.pkt_type = PTP_PKTTYPE_INITEVENTREQ;
  evtreq.conn_id = conn_id;
  send(sock_event, &evtreq, sizeof(evtreq), 0);

  // receive init even ack on sock_event
  uint8_t evtack_buf[64] = {0};
  recv_ptpip(sock_event, evtack_buf, sizeof(evtack_buf));
  ptpip_pkthdr_t *evtack = (ptpip_pkthdr_t*)evtack_buf;
  if (evtack->pkt_type != PTP_PKTTYPE_INITEVENTACK) {
    ESP_LOGE(TAG, "expected event ack, got 0x%08lX", evtack->pkt_type);
    close(sock_main);
    close(sock_event);
    vTaskDelete(NULL);
    return;
  }
  ESP_LOGI(TAG, "event socket ready");


  // OpenSession
  transaction_id = 1; // reset transaction_id for OpenSession
  uint32_t open_params[1] = {1}; // just session_id
  send_oper_req(sock_main, PTP_OPCODE_OpenSession, open_params, 1, NULL, 0);

  // drain until we get the response matching our transaction id
  uint8_t resp[512] = {0};
  while (1) {
    int n = recv_ptpip(sock_main, resp, sizeof(resp));
    if (n <= 0) {
      ESP_LOGE(TAG, "OpenSession recv failed");
      break;
    }

    // top up if we got less than the full packet
    ptpip_pkthdr_t *resp_hdr = (ptpip_pkthdr_t*)resp;
    ptpip_pkt_operresp_t *operresp = (ptpip_pkt_operresp_t*)resp;
    if (resp_hdr->pkt_type == PTP_PKTTYPE_OPERRESP) {
      if (operresp->resp_code == PTP_RESPCODE_OK) {
        ESP_LOGI(TAG, "OpenSession succeeded");
      } else {
        ESP_LOGE(TAG, "OpenSession failed: 0x%04X", operresp->resp_code);
      }
      break; // got our response
    }
    // otherwise keep draining
  }


  //Sony init substeps
  typedef struct {
    uint16_t op_code;
    uint32_t params[3];
    uint8_t params_cnt;
  } init_step_t;

  static const init_step_t init_steps[] = {
    { PTP_OPCODE_GetDeviceInfo,              {0,     0, 0}, 0 },
    { PTP_OPCODE_GetStorageIDs,              {0,     0, 0}, 0 },
    { SONYALPHA_OPCODE_SDIOConnect,          {1,     0, 0}, 3 },
    { SONYALPHA_OPCODE_SDIOConnect,          {2,     0, 0}, 3 },
    { SONYALPHA_OPCODE_SDIOGetExtDeviceInfo, {0x12C, 0, 0}, 3 },
    { SONYALPHA_OPCODE_SDIOConnect,          {3,     0, 0}, 3 },
    { SONYALPHA_OPCODE_SDIOGetExtDeviceInfo, {0x12C, 0, 0}, 3 },
  };

  uint8_t *substep_resp = (uint8_t*)malloc(1024 * 6);
  if (substep_resp == NULL) {
    ESP_LOGE(TAG, "failed to allocate substep response buffer");
    close(sock_main);
    close(sock_event);
    vTaskDelete(NULL);
    return;
  }
  memset(substep_resp, 0, 1024 * 6);


  for (int i = 0; i < 7; i++) {
    send_oper_req(sock_main, init_steps[i].op_code, (uint32_t*)init_steps[i].params, init_steps[i].params_cnt, NULL, 0);

    // drain packets until we get an operresp
    // some steps return data packets before the response
    while (1) {
      int n = recv_ptpip(sock_main, substep_resp, 1024 * 6);
      if (n <= 0) {ESP_LOGE(TAG, "substep %d recv failed", i); break; }

      ptpip_pkthdr_t *sh = (ptpip_pkthdr_t*)substep_resp;
      uint32_t pkt_type = sh->pkt_type;

      //ESP_LOGI(TAG, "substep %d pkt_type=0x%08lX len=%d", i, sh->pkt_type, n); // don't need substep debugging anymore

      // dump the control-code array from SDIOGetExtDeviceInfo: payload = version(2), propcodes[u32 cnt + u16s], controlcodes[u32 cnt + u16s]
      if ((pkt_type == PTP_PKTTYPE_DATA || pkt_type == PTP_PKTTYPE_ENDDATA) && init_steps[i].op_code == SONYALPHA_OPCODE_SDIOGetExtDeviceInfo) {
        uint8_t *p = substep_resp + 12;
        uint32_t off = 2, cnt1, cnt2;
        memcpy(&cnt1, p + off, 4); off += 4 + cnt1 * 2;
        memcpy(&cnt2, p + off, 4); off += 4;
        // for (uint32_t k = 0; k < cnt2 && (int)(12 + off + k * 2 + 2) <= n; k++)
        //   ESP_LOGI(TAG, "substep %d ctrl[%lu]=0x%04X", i, k, *(uint16_t*)(p + off + k * 2));
      }

      if (pkt_type == PTP_PKTTYPE_OPERRESP) {
        ptpip_pkt_operresp_t *sr = (ptpip_pkt_operresp_t*)substep_resp;
        ESP_LOGI(TAG, "substep %d complete, resp=0x%04X", i, sr->resp_code);
        break;
      }
    }
  }

  ESP_LOGI(TAG, "Sony init substeps complete");
  free(substep_resp);

  // switch to MF
  uint16_t mode = SONYALPHA_AFMODE_MF;
  uint32_t fm_params[1] = { SONYALPHA_PROPCODE_FocusMode };
  send_oper_req(sock_main, SONYALPHA_OPCODE_SetControlDeviceB, fm_params, 1, &mode, sizeof(mode));

  // reusing resp[512] from earlier
  while (1) {
    int n = recv_ptpip(sock_main, resp, sizeof(resp));
    if (n <= 0) { ESP_LOGE(TAG, "set FocusMode recv failed"); break; }
    ptpip_pkthdr_t *h = (ptpip_pkthdr_t*)resp;
    if (h->pkt_type == PTP_PKTTYPE_OPERRESP) {
      ptpip_pkt_operresp_t *r = (ptpip_pkt_operresp_t*)resp;
      ESP_LOGI(TAG, "FocusMode set, resp=0x%04X", r->resp_code);
      break;
    }
  }




  while (1) {
    uint32_t mm = focus_get_distance();
    uint8_t target = dist_to_pct(mm);

    uint8_t pos = read_mf_dist(sock_main);
    int err = (int)target - (int)pos;
    int mag = abs(err);
    int16_t step;

    if (mag <= MM28_DEADBAND) { // within deadband, check again in 100 ms
      vTaskDelay(pdMS_TO_TICKS(100));
      continue;
    } else {
      int16_t size = (mag > 15) ? 7 : (mag > 5) ? 3 : 1; // far/mid/near
      step = (err > 0) ? size : -size; // sign = direction
      
    }

    step_focus(sock_main, resp, sizeof(resp), step);
    
    // wait until the lens settles before the next step, so the lens doesn't drop the command
    uint8_t prev;
    int settle = 0;
    do {
      prev = pos;
      vTaskDelay(pdMS_TO_TICKS(150));
      pos = read_mf_dist(sock_main);
    } while (pos != prev && ++settle < 40);
  }


  // // read only test
  // while (1) {
  //   current_dist = read_mf_dist(sock_main);
  //   ESP_LOGI(TAG, "current dist: %d", current_dist);
  //   vTaskDelay(pdMS_TO_TICKS(1000));
  // }


  // // up and down focus test
  // while (1) {

  //   // read distance
  //   current_dist = read_mf_dist(sock_main);
  //   ESP_LOGI(TAG, "current dist: %d", current_dist);

  //   // go back and forth between 0 and 100
  //   if (current_dist == 0) {
  //     // step focus farther
  //     step = SONYALPHA_FOCUSSTEP_FARTHER_LARGE;
  //   } else if (current_dist == 100) {
  //     // step focus closer
  //     step = SONYALPHA_FOCUSSTEP_CLOSER_LARGE;
  //   }

  //   step_focus(sock_main, resp, sizeof(resp), step);

  //   // wait until the lens settles before the next step, so the lens doesn't drop the command
  //   uint8_t prev;
  //   int settle = 0;
  //   do {
  //     prev = current_dist;
  //     vTaskDelay(pdMS_TO_TICKS(150));
  //     current_dist = read_mf_dist(sock_main);
  //   } while (current_dist != prev && ++settle < 40);

  //   // // delay for 1 second
  //   // vTaskDelay(pdMS_TO_TICKS(1000));
  // }

  close(sock_main);
  close(sock_event);
  vTaskDelete(NULL);

}


// void app_main(void)
// {
//     esp_err_t ret = nvs_flash_init();
//     if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
//       ESP_ERROR_CHECK(nvs_flash_erase());
//       ret = nvs_flash_init();
//     }
//     ESP_ERROR_CHECK(ret);

//     ESP_ERROR_CHECK(esp_netif_init());
//     ESP_ERROR_CHECK(esp_event_loop_create_default());
//     ESP_ERROR_CHECK(example_connect()); // to test connecting to WiFi

//     xTaskCreate(&ptp_task, "ptp_task", 1024 * 16, NULL, 5, NULL);
// }
