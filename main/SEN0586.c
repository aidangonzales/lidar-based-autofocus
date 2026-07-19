#include <stdint.h>
#include <stddef.h>
#include <string.h>
#include "SEN0586.h"
#include "uart.h"
#include "driver/uart.h"

// https://github.com/May-DFRobot/DFRobot/blob/master/SEN0586_Communication_protocol-EN.pdf

uint8_t high_speed_mode = 0;


void SEN0586_ParserReset(sen_parser_t* parser) {
    parser->state = PS_WAIT_HEADER;
    parser->payload_idx = 0;
}

bool SEN0586_ParserFeed(sen_parser_t *p, uint8_t b, uint8_t *out_key, uint8_t *out_payload, size_t *out_len) {
    switch (p->state) {
        case PS_WAIT_HEADER:
            if (b == FRAME_HEADER) p->state = PS_READ_KEY;
            break;

        case PS_READ_KEY:
            p->key = b;
            p->payload_idx = 0;
            switch (b) {
                case Measurement_Data_Return: p->payload_len = 4; break;
                case High_Speed_Measurement_Data_Return: p->payload_len = 40; break;
                default: p->payload_len = 4; break;
            }
            p->state = (p->payload_len == 0) ? PS_READ_CRC : PS_READ_PAYLOAD;
            break;
        
        case PS_READ_PAYLOAD:
            p->payload[p->payload_idx++] = b;
            if (p->payload_idx == p->payload_len) p->state = PS_READ_CRC;
            break;

        case PS_READ_CRC:
            p->crc_recv = b;
            p->state = PS_READ_END;
            break;

        case PS_READ_END:
            bool status = false;
            if (b == FRAME_END) {
                // calculate crc
                uint8_t buf[1 + sizeof(p->payload)];
                buf[0] = p->key;
                memcpy(&buf[1], p->payload, p->payload_len);
                uint8_t crc_calc = crc_high_first(buf, 1 + p->payload_len);
                if (crc_calc == p->crc_recv) {
                    *out_key = p->key;
                    memcpy(out_payload, p->payload, p->payload_len);
                    *out_len = p->payload_len;
                    status = true;
                }
            }
            p->state = PS_WAIT_HEADER;
            return status;
    }
    return false;
}





// pulled straight from datasheet
uint8_t crc_high_first(uint8_t *ptr, uint8_t len) {
    uint8_t i;
    uint8_t crc = 0x00;
    while (len--) {
        crc ^= *ptr++;
        for (i = 8; i > 0; --i) {
            if (crc & 0x80) {
                crc = (crc << 1) ^ 0x31;
            } else {
                crc = (crc << 1);
            }
        }
    }
    return crc;
}




// used to have device address in here, but not needed I don't think
SEN_Status_t SEN0586_SendCommand(int key, int value) {

    uint8_t frame[8];
    frame[0] = FRAME_HEADER;
    frame[1] = key;
    frame[2] = (value >> 24) & 0xFF;
    frame[3] = (value >> 16) & 0xFF;
    frame[4] = (value >> 8) & 0xFF;
    frame[5] = value & 0xFF;
    frame[6] = crc_high_first(&frame[1], 5);
    frame[7] = FRAME_END;

    int result = sendData("SEN0586", frame, FRAME_SIZE);

    if (result < 0) return SEN_ERROR;

    return SEN_OK;
}

static uint8_t baud_rate_to_index(uint32_t Baud_Rate) {
    switch (Baud_Rate) {
        case 0:      return 0x00; // adaptive
        case 300:    return 0x01;
        case 9600:   return 0x06;
        case 19200:  return 0x08;
        case 38400:  return 0x09;
        case 57600:  return 0x0B;
        case 115200: return 0x0C;
        case 230400: return 0x0D;
        case 460800: return 0x0F;
        case 921600: return 0x10;
        default:     return 0xFF; // invalid
    }
}

SEN_Status_t SEN0586_Init(uint32_t Measurement_Frequency, uint32_t Measurement_Mode, uint32_t Device_Address, uint32_t Baud_Rate) {
    if (Measurement_Frequency < 1 || Measurement_Frequency > 2000) {
        return SEN_ERROR;
    }

    if (Measurement_Frequency > 500) {
        high_speed_mode = 1;
    } else {
        high_speed_mode = 0;
    }

    if (Measurement_Mode > 3) {
        return SEN_ERROR;
    }

    if (Device_Address < 0x01 || Device_Address > 0xFF) {
        return SEN_ERROR;
    }

    if (Baud_Rate != 0 && Baud_Rate != 9600 && Baud_Rate != 19200 && Baud_Rate != 38400 && Baud_Rate != 57600 && Baud_Rate != 115200 && Baud_Rate != 460800 && Baud_Rate != 921600) {
        return SEN_ERROR;
    }

    // set device address second
    if (SEN0586_SendCommand(Configure_Device_Address, Device_Address) != SEN_OK) {
        return SEN_ERROR;
    }

    vTaskDelay(pdMS_TO_TICKS(20)); // wait for the sensor to process the command

    // set measurement frequency
    if (SEN0586_SendCommand(Set_Measurement_Frequency, Measurement_Frequency) != SEN_OK) {
        return SEN_ERROR;
    }
    
    vTaskDelay(pdMS_TO_TICKS(20)); // wait for the sensor to process the command


    // set measurement mode
    if (SEN0586_SendCommand(Set_Measurement_Mode, Measurement_Mode) != SEN_OK) {
        return SEN_ERROR;
    }

    vTaskDelay(pdMS_TO_TICKS(20)); // wait for the sensor to process the command


    // format data
    if (SEN0586_SendCommand(Format_Data, 0x01) != SEN_OK) {
        return SEN_ERROR;
    }

    vTaskDelay(pdMS_TO_TICKS(20)); // wait for the sensor to process the command


    // set baud rate last
    if (SEN0586_SendCommand(Set_Baud_Rate, baud_rate_to_index(Baud_Rate)) != SEN_OK) {
        return SEN_ERROR;
    }

    vTaskDelay(pdMS_TO_TICKS(20)); // wait for the sensor to process the command



    return SEN_OK;
}