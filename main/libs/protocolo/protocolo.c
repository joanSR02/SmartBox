#include "protocolo.h"

#include <string.h>     // memset, memcpy
#include <stdbool.h>    // bool
#include <stdint.h>     // uint8_t
#include <stddef.h>     // size_t
#include "esp_log.h"    // ESP_LOGE
#include <stdio.h>


dlt645_frame_t frame = {
    .estado = PARSE_START_FRAME
};
dlt645_frame_t frame_ant = {0};

static parseState_t validarEstructuraTrama(const uint8_t *data)
{
    switch (frame.estado)
    {
        case PARSE_START_FRAME:
            if (data[0] == 0x68) {
                memset(&frame, 0, sizeof(frame));
                frame.start_frame = data[0];
                frame.estado = PARSE_ADDRESS;
            } else {
                return dataError;
            }
            break;

        case PARSE_ADDRESS:
            frame.address[frame.index] = *data;
            frame.index++;
            if (frame.index >= 6) {
                // Dirección completa
                frame.index = 0;
                frame.estado = PARSE_SECOND_START_FRAME;
            }
            break;

        case PARSE_SECOND_START_FRAME:
            if (*data == 0x68) {
                frame.second_start_frame = *data;
                frame.estado = PARSE_CONTROL_CODE;
            } else {
                return dataError;
            }
            break;

        case PARSE_CONTROL_CODE:
            frame.control_code = *data;
            frame.estado = PARSE_DATA_LENGTH;
            break;

        case PARSE_DATA_LENGTH:
            frame.len_data = *data;
            frame.index = 0;
            frame.estado = PARSE_DATA;
            break;

        case PARSE_DATA:
            frame.data[frame.index] = *data;
            frame.index++;
            if (frame.index < frame.len_data) {
                // Todavía no hemos leído toda la data
            } else {
                // Data completa
                frame.index = 0;
                frame.estado = PARSE_CHECKSUM;
            }
            break;

        case PARSE_CHECKSUM:
            frame.checksum = data[0];
            frame.estado = PARSE_END_FRAME;
            break;

        case PARSE_END_FRAME:
            if (data[0] == 0x16) {
                frame.end_frame = data[0];
                frame.estado = PARSE_DONE;
                return dataComplete;
            } else {
                return dataError;
            }
            break;

        default:
            return dataError;
    }
    return waittingData;
}
bool static validar_checksum(dlt645_frame_t *frame)
{
    uint8_t *ptr = &frame->start_frame; // puntero al primer byte del frame
    int total_bytes = 10 + frame->len_data; // start + address + second_start + control + len_data + data
    uint8_t suma = 0;

    for (int i = 0; i < total_bytes; i++) {
        suma += ptr[i];
        ESP_LOGI("PROTOCOLO", "Byte %d: %02X, Suma parcial: %02X", i, ptr[i], suma);
    }
    ESP_LOGI("PROTOCOLO", "Checksum calculado: %02X, Checksum recibido: %02X", suma, frame->checksum);
    suma = suma & 0xFF;
    return (suma == frame->checksum);
}
void print_frame(const dlt645_frame_t *f)
{
    printf("Start Frame: %02X\n", f->start_frame);

    printf("Address: ");
    for (int i = 0; i < 6; i++) {
        printf("%02X ", f->address[i]);
    }
    printf("\n");

    printf("Second Start: %02X\n", f->second_start_frame);
    printf("Control Code: %02X\n", f->control_code);
    printf("Length: %d\n", f->len_data);

    printf("Data: ");
    for (int i = 0; i < f->len_data; i++) {
        printf("%02X ", f->data[i]);
    }
    printf("\n");

    printf("Checksum: %02X\n", f->checksum);
    printf("End Frame: %02X\n\n", f->end_frame);
}
parseState_t protocolo_dlt645(const uint8_t *data, size_t data_len)
{
    // frame[0] = 0x68
    // frame[1..6] = address (6 bytes)
    // frame[7] = 0x68
    // frame[8] = control
    // frame[9] = len
    // frame[10..10+len-1] = data (encoded +0x33)
    // frame[10+len] = checksum
    // frame[10+len+1] = 0x16
    int total_save = 0;
    if (data_len > 0) {
        while (total_save < data_len) {
            parseState_t state = validarEstructuraTrama(&data[total_save]);
            if (state == dataError) {
                //IMPRIMIR EL ESTADO DEL FRAME PARA DEBUG
                ESP_LOGE("PROTOCOLO", "Error en el estado del frame: %d", frame.estado);
                print_frame(&frame);
                frame.estado = PARSE_START_FRAME; // reiniciar
                return dataError;
            }

            if (state == dataComplete) {
                frame.estado = PARSE_START_FRAME; // preparar para la siguiente trama
                if (validar_checksum(&frame)) {
                    
                    // Trama válida
                    frame_ant = frame;
                    return dataComplete;
                } else {
                    ESP_LOGE("PROTOCOLO", "Checksum inválido");
                    print_frame(&frame);
                    return dataError; // checksum inválido
                }
            }
            total_save++;
        }
        return waittingData;   // aún faltan datos
    }else{
        ESP_LOGE("PROTOCOLO", "No hay datos para procesar");
        return dataError;
    }
}