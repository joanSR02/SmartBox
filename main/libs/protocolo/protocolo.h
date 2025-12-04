#ifndef PROTOCOLO_H
#define PROTOCOLO_H

#include <stdint.h>   // uint8_t, uint16_t
#include <stddef.h>   // size_t
#include <stdbool.h>  // bool, true, false

// ================= PROTOCOLO DL/T 645-1997 =================
typedef enum {
    PARSE_START_FRAME,
    PARSE_ADDRESS,
    PARSE_SECOND_START_FRAME,
    PARSE_CONTROL_CODE,
    PARSE_DATA_LENGTH,
    PARSE_DATA,
    PARSE_CHECKSUM,
    PARSE_END_FRAME,
    PARSE_DONE
} estructuraFrame_validador_t;
typedef struct {
    uint8_t start_frame;       // 0x68
    uint8_t address[6];        // Dirección LSB primero
    uint8_t second_start_frame;// 0x68
    uint8_t control_code;      // Ej: 0x11, 0x1C, 0x91, 0x5C, etc
    uint8_t len_data;               // Cantidad de bytes en DATA
    uint8_t data[256];            // el campo DATA está codificado sumando 0x33 a cada byte
    uint8_t checksum;
    uint8_t end_frame;         // 0x16

    // Campos de control (no forman parte del frame real)
    estructuraFrame_validador_t estado;  // en qué parte del frame estamos
    uint8_t index; // índice para recorrer la data
} dlt645_frame_t;

// Estados del parser
typedef enum{
    waittingData = 0,
    dataComplete = 1,
    dataError = 2,
} parseState_t;

extern dlt645_frame_t frame_ant;
extern bool result_frame_ant_exists;

parseState_t protocolo_dlt645(const uint8_t *data, size_t data_len);
void print_frame(const dlt645_frame_t *f);
#endif