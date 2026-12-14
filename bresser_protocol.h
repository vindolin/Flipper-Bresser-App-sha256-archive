/*
 * Bresser 5-in-1 / 6-in-1 868 MHz weather sensor protocol decoding.
 *
 * The sensors transmit FSK-PCM (NRZ) at 8.21 kBaud:
 *   0xAA * 5, 0x2D, 0xD4, 26 payload bytes
 *
 * This module contains no hardware dependencies so it can be unit-tested
 * on a PC.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#define BRESSER_PACKET_LEN 26
#define BRESSER_SYNC_NORMAL 0xAA2DD4u
#define BRESSER_SYNC_INVERTED 0x55D22Bu

typedef enum {
    BresserProtocolNone = 0,
    BresserProtocol5in1,
    BresserProtocol6in1,
} BresserProtocol;

typedef enum {
    BresserFieldTemp = (1 << 0),
    BresserFieldHumidity = (1 << 1),
    BresserFieldWind = (1 << 2),
    BresserFieldRain = (1 << 3),
    BresserFieldUv = (1 << 4),
    BresserFieldSoilMoisture = (1 << 5),
} BresserField;

typedef struct {
    uint32_t id;
    BresserProtocol protocol;
    uint8_t sensor_type;
    uint8_t channel;
    bool startup;
    bool battery_ok;
    uint8_t frame_flags;
    uint8_t fields;

    float temp_c;
    uint8_t humidity;
    float wind_avg_ms;
    float wind_gust_ms;
    float wind_dir_deg;
    float rain_mm;
    float uv;
    uint8_t soil_moisture_pct;
} BresserReading;

typedef struct {
    uint32_t shift;
    int32_t acc_x10; /* fractional bit accumulator, 0.1 us units */
    int32_t bit_us_x10; /* current bit length estimate */
    uint32_t alt_sum_us;
    uint8_t alt_count;
    uint32_t alt_last_us;

    uint8_t bytes[BRESSER_PACKET_LEN];
    uint8_t byte_count;
    uint8_t bit_count;
    uint8_t current_byte;
    bool collecting;
    bool inverted;
} BresserBitDecoder;

void bresser_bit_decoder_reset(BresserBitDecoder* decoder);

/*
 * Feed one demodulated level/duration pair (as delivered by the Sub-GHz
 * async capture).  Returns true when a complete 26-byte packet has been
 * assembled.  `packet` is always written when true; `inverted` tells whether
 * the receiver polarity was inverted.
 */
bool bresser_bit_decoder_feed(
    BresserBitDecoder* decoder,
    bool level,
    uint32_t duration_us,
    uint8_t packet[BRESSER_PACKET_LEN],
    bool* inverted);

/* Decode a 26-byte packet. Returns protocol on success, None on failure. */
BresserProtocol bresser_decode_packet(const uint8_t packet[BRESSER_PACKET_LEN], BresserReading* out);

const char* bresser_protocol_name(BresserProtocol protocol);
const char* bresser_sensor_type_name(BresserProtocol protocol, uint8_t sensor_type);
