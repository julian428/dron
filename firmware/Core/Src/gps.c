#include "gps.h"
#include <string.h>
#include <stdlib.h>
#include <stdio.h>

#define GPS_BUFFER_SIZE 128

static gps_t gps_data;
static uint8_t gps_buffer[GPS_BUFFER_SIZE];
static uint8_t gps_buf_idx = 0;
static UART_HandleTypeDef *gps_huart;
static uint8_t rx_byte;

void gps_init(UART_HandleTypeDef *huart) {
    gps_huart = huart;
    memset(&gps_data, 0, sizeof(gps_t));
    HAL_UART_Receive_IT(gps_huart, &rx_byte, 1);
}

gps_t* gps_get_data(void) {
    return &gps_data;
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart) {
    if (huart->Instance == gps_huart->Instance) {
        gps_decode(rx_byte);
        HAL_UART_Receive_IT(gps_huart, &rx_byte, 1);
    }
}

static float nmea_to_decimal(float nmea_coord, char direction) {
    int degrees = (int)(nmea_coord / 100.0);
    float minutes = nmea_coord - (degrees * 100.0);
    float decimal = degrees + (minutes / 60.0);
    if (direction == 'S' || direction == 'W') {
        decimal = -decimal;
    }
    return decimal;
}

static char* get_field(char *line, int index) {
    static char field_buffer[32];
    int current_index = 0;
    char *start = line;
    char *end;

    while (current_index < index) {
        start = strchr(start, ',');
        if (start == NULL) return NULL;
        start++;
        current_index++;
    }

    end = strchr(start, ',');
    if (end == NULL) {
        end = strchr(start, '*');
    }

    if (end == NULL) {
        strcpy(field_buffer, start);
    } else {
        int length = end - start;
        if (length >= (int)sizeof(field_buffer)) length = sizeof(field_buffer) - 1;
        strncpy(field_buffer, start, length);
        field_buffer[length] = '\0';
    }

    return field_buffer;
}

static void gps_parse_line(char *line) {
    if (strncmp(line, "$GPGGA", 6) == 0) {
        char *lat_str = get_field(line, 2);
        char *lat_dir = get_field(line, 3);
        char *lon_str = get_field(line, 4);
        char *lon_dir = get_field(line, 5);
        char *fix_str = get_field(line, 6);
        char *sat_str = get_field(line, 7);
        char *alt_str = get_field(line, 9);

        if (lat_str && *lat_str && lat_dir && *lat_dir) {
            gps_data.latitude = nmea_to_decimal(atof(lat_str), *lat_dir);
        }
        if (lon_str && *lon_str && lon_dir && *lon_dir) {
            gps_data.longitude = nmea_to_decimal(atof(lon_str), *lon_dir);
        }
        if (fix_str && *fix_str) {
            gps_data.fix_quality = atoi(fix_str);
        }
        if (sat_str && *sat_str) {
            gps_data.satellites = atoi(sat_str);
        }
        if (alt_str && *alt_str) {
            gps_data.altitude = atof(alt_str);
        }
    } else if (strncmp(line, "$GPRMC", 6) == 0) {
        char *status = get_field(line, 2);
        char *speed = get_field(line, 7);
        char *course = get_field(line, 8);

        if (status) {
            gps_data.is_valid = (*status == 'A');
        }
        if (speed && *speed) {
            gps_data.speed = atof(speed) * 1.852f;
        }
        if (course && *course) {
            gps_data.course = atof(course);
        }
    }
}

void gps_decode(uint8_t data) {
    if (data == '\n' || data == '\r') {
        if (gps_buf_idx > 0) {
            gps_buffer[gps_buf_idx] = '\0';
            gps_parse_line((char*)gps_buffer);
            gps_buf_idx = 0;
        }
    } else {
        if (gps_buf_idx < GPS_BUFFER_SIZE - 1) {
            gps_buffer[gps_buf_idx++] = data;
        } else {
            gps_buf_idx = 0;
        }
    }
}
