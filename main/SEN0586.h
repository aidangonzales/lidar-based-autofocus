#include <stdint.h>
#include <stddef.h>

// https://github.com/May-DFRobot/DFRobot/blob/master/SEN0586_Communication_protocol-EN.pdf

// frame structure:
// 1 byte header (0x55)
// 1 byte key
// 4 byte value
// 1 byte checksum (CRC8)
// 1 byte frame end (0xAA)

#ifndef SEN0586_H
#define SEN0586_H

// status datatype
typedef int8_t SEN_Status_t;
#define SEN_OK 0
#define SEN_ERROR -1

// parser state machine
typedef enum {
    PS_WAIT_HEADER,
    PS_READ_KEY,
    PS_READ_PAYLOAD,
    PS_READ_CRC,
    PS_READ_END,
} parser_state_t;

// parser structure
typedef struct {
    parser_state_t state;
    uint8_t key;
    uint8_t payload[64];
    size_t payload_len;
    size_t payload_idx;
    uint8_t crc_recv;
} sen_parser_t;


// frame parameters
#define FRAME_HEADER 0x55
#define FRAME_END 0xAA
#define FRAME_SIZE 8

// command keys
#define Get_ID 0x01
#define Get_Temperature 0x02
#define Set_Measurement_Frequency 0x03
#define Format_Data 0x04
#define Set_Measurement_Mode 0x0D
#define Start_Measurement 0x05
#define Stop_Measurement 0x06
#define Measurement_Data_Return 0x07
#define High_Speed_Measurement_Data_Return 0x0E
#define Save_Settings 0x08
#define Get_Serial_Number 0x0A
#define Configure_Device_Address 0x11
#define Set_Baud_Rate 0x12

// function prototypes
SEN_Status_t SEN0586_SendCommand(int key, int value);
SEN_Status_t SEN0586_Init(uint32_t Measurement_Frequency, uint32_t Measurement_Mode, uint32_t Device_Address, uint32_t Baud_Rate);
void SEN0586_ParserReset(sen_parser_t* parser);
bool SEN0586_ParserFeed(sen_parser_t *p, uint8_t b, uint8_t *out_key, uint8_t *out_payload, size_t *out_len);
uint8_t crc_high_first(uint8_t *ptr, uint8_t len);

#endif // SEN0586_H
