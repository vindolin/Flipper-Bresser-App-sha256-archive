#include "bresser_protocol.h"

#include <string.h>

#define BIT_US_X10_DEFAULT 1218u /* 8.210 kBaud = 121.8 us per bit */
#define GAP_US 30000u
#define MAX_RUN_BITS 128u

static uint16_t lfsr_digest16(
    const uint8_t* message,
    unsigned bytes,
    uint16_t gen,
    uint16_t key) {
    uint16_t sum = 0;
    for(unsigned k = 0; k < bytes; ++k) {
        uint8_t data = message[k];
        for(int i = 7; i >= 0; --i) {
            if((data >> i) & 1) sum ^= key;
            if(key & 1) {
                key = (key >> 1) ^ gen;
            } else {
                key = (key >> 1);
            }
        }
    }
    return sum;
}

static unsigned add_bytes(const uint8_t* message, unsigned num_bytes) {
    unsigned result = 0;
    for(unsigned i = 0; i < num_bytes; ++i) result += message[i];
    return result;
}

static bool bcd_nibbles_valid(uint8_t value, uint8_t count) {
    for(uint8_t i = 0; i < count; ++i) {
        if(((value >> (i * 4)) & 0x0f) > 9) return false;
    }
    return true;
}

static uint8_t bcd_to_u8(uint8_t value) {
    return ((value >> 4) & 0x0f) * 10 + (value & 0x0f);
}

void bresser_bit_decoder_reset(BresserBitDecoder* decoder) {
    decoder->shift = 0;
    decoder->acc_x10 = 0;
    decoder->bytes[0] = 0;
    decoder->byte_count = 0;
    decoder->bit_count = 0;
    decoder->current_byte = 0;
    decoder->collecting = false;
    decoder->inverted = false;
    decoder->alt_sum_us = 0;
    decoder->alt_count = 0;
    decoder->alt_last_us = 0;
    if(decoder->bit_us_x10 < 700 || decoder->bit_us_x10 > 2200) {
        decoder->bit_us_x10 = BIT_US_X10_DEFAULT;
    }
}

/* Track the bit length from single-bit pulses (the 0xAA preamble is ideal
 * for this).  Pulses that are clearly 2+ bits are ignored. */
static void track_bit_length(BresserBitDecoder* decoder, uint32_t duration_us) {
    /* Once the sync word is found the bit rate is known well enough; do not
     * let payload jitter re-tune it. */
    if(decoder->collecting) return;
    if(duration_us < 70 || duration_us > 220) {
        decoder->alt_count = 0;
        decoder->alt_sum_us = 0;
        return;
    }

    uint32_t estimate_us = decoder->bit_us_x10 / 10;
    if(duration_us * 4 < estimate_us * 3 || duration_us * 3 > estimate_us * 4) {
        decoder->alt_count = 0;
        decoder->alt_sum_us = 0;
        return;
    }

    decoder->alt_sum_us += duration_us;
    if(decoder->alt_count < 255) decoder->alt_count++;
    decoder->alt_last_us = duration_us;

    if(decoder->alt_count >= 8) {
        int32_t average_us_x10 = (int32_t)((decoder->alt_sum_us * 10) / decoder->alt_count);
        if(average_us_x10 >= 800 && average_us_x10 <= 1800) {
            decoder->bit_us_x10 = average_us_x10;
        }
    }
}

static bool decode_6in1(const uint8_t* msg, BresserReading* out);

static bool push_bit(BresserBitDecoder* decoder, bool bit, uint8_t* packet, bool* inverted) {
    if(!decoder->collecting) {
        decoder->shift = (decoder->shift << 1) | (bit ? 1u : 0u);
        uint32_t pattern = decoder->shift & 0x00ffffffu;
        if(pattern == BRESSER_SYNC_NORMAL || pattern == BRESSER_SYNC_INVERTED) {
            decoder->collecting = true;
            decoder->inverted = (pattern == BRESSER_SYNC_INVERTED);
            decoder->byte_count = 0;
            decoder->bit_count = 0;
            decoder->current_byte = 0;
        }
        return false;
    }

    decoder->current_byte = (uint8_t)((decoder->current_byte << 1) | (bit ? 1u : 0u));
    decoder->bit_count++;
    if(decoder->bit_count == 8) {
        decoder->bytes[decoder->byte_count++] =
            decoder->inverted ? (uint8_t)~decoder->current_byte : decoder->current_byte;
        decoder->bit_count = 0;
        decoder->current_byte = 0;

        /* 6-in-1 messages are fully described by the first 18 bytes; the
         * sensor stops transmitting after them (or sends a fixed trailer).
         * Check early so we do not have to wait for trailing zero bytes. */
        if(decoder->byte_count == 18) {
            BresserReading probe;
            if(decode_6in1(decoder->bytes, &probe)) {
                memset(packet, 0, BRESSER_PACKET_LEN);
                memcpy(packet, decoder->bytes, 18);
                *inverted = decoder->inverted;
                decoder->collecting = false;
                decoder->byte_count = 0;
                decoder->shift = 0;
                return true;
            }
        }

        if(decoder->byte_count == BRESSER_PACKET_LEN) {
            memcpy(packet, decoder->bytes, BRESSER_PACKET_LEN);
            *inverted = decoder->inverted;
            decoder->collecting = false;
            decoder->byte_count = 0;
            decoder->shift = 0;
            return true;
        }
    }
    return false;
}

bool bresser_bit_decoder_feed(
    BresserBitDecoder* decoder,
    bool level,
    uint32_t duration_us,
    uint8_t packet[BRESSER_PACKET_LEN],
    bool* inverted) {
    if(decoder->bit_us_x10 == 0) decoder->bit_us_x10 = BIT_US_X10_DEFAULT;

    if(duration_us >= GAP_US) {
        /* Idle line / end of burst.  A trailing run of equal bits has no
         * edges, so complete a partially collected frame using the last
         * known level (capped to one packet worth of bits). */
        bool completed = false;
        if(decoder->collecting) {
            int32_t pending = ((int32_t)duration_us * 10 + decoder->bit_us_x10 / 2) /
                              decoder->bit_us_x10;
            if(pending > (int32_t)MAX_RUN_BITS) pending = MAX_RUN_BITS;
            for(int32_t i = 0; i < pending && !completed; ++i) {
                completed = push_bit(decoder, level, packet, inverted);
            }
        }
        decoder->shift = 0;
        decoder->collecting = false;
        decoder->byte_count = 0;
        decoder->bit_count = 0;
        decoder->current_byte = 0;
        decoder->alt_count = 0;
        decoder->alt_sum_us = 0;
        return completed;
    }

    track_bit_length(decoder, duration_us);

    /* Quantize each level run independently.  The run is an integer number
     * of bit periods; carrying a fractional phase across runs would let it
     * cross a bit boundary and insert/lose a bit in long runs. */
    int32_t bits = ((int32_t)duration_us * 10 + decoder->bit_us_x10 / 2) /
                   decoder->bit_us_x10;
    if(bits <= 0) return false;
    if(bits > (int32_t)MAX_RUN_BITS) {
        decoder->shift = 0;
        decoder->collecting = false;
        decoder->byte_count = 0;
        decoder->bit_count = 0;
        decoder->current_byte = 0;
        return false;
    }

    bool completed = false;
    for(int32_t i = 0; i < bits; ++i) {
        if(push_bit(decoder, level, packet, inverted)) completed = true;
    }
    return completed;
}

static bool decode_6in1(const uint8_t* msg, BresserReading* out) {
    uint16_t digest_stored = (uint16_t)((msg[0] << 8) | msg[1]);
    uint16_t digest_calc = lfsr_digest16(&msg[2], 15, 0x8810, 0x5412);
    if(digest_stored != digest_calc) return false;
    if((add_bytes(&msg[2], 16) & 0xff) != 0xff) return false;

    memset(out, 0, sizeof(*out));
    out->protocol = BresserProtocol6in1;
    out->id = ((uint32_t)msg[2] << 24) | ((uint32_t)msg[3] << 16) |
              ((uint32_t)msg[4] << 8) | msg[5];
    out->sensor_type = msg[6] >> 4;
    out->channel = msg[6] & 0x07;
    out->startup = (msg[6] & 0x08) == 0;
    out->battery_ok = (msg[13] >> 1) & 1;
    out->frame_flags = msg[16] & 0x0f;

    uint8_t type = out->sensor_type;

    /* Temperature / humidity / UV frame */
    if(out->frame_flags == 0) {
        bool temp_bcd_ok = bcd_nibbles_valid(msg[12], 2) && ((msg[13] >> 4) & 0x0f) <= 9;
        bool hum_bcd_ok = bcd_nibbles_valid(msg[14], 2);
        if(temp_bcd_ok) {
            bool negative = (msg[13] >> 3) & 1;
            int temp_raw = (msg[12] >> 4) * 100 + (msg[12] & 0x0f) * 10 + (msg[13] >> 4);
            float temp = (negative ? (temp_raw - 1000) : temp_raw) * 0.1f;
            /* 3-in-1 Professional Wind Gauge temperature sign quirk. */
            if(temp < -50.0f) temp = -(float)temp_raw * 0.1f;
            out->temp_c = temp;
            out->fields |= BresserFieldTemp;
        }
        if(hum_bcd_ok) {
            out->humidity = (msg[14] >> 4) * 10 + (msg[14] & 0x0f);
            out->fields |= BresserFieldHumidity;
        }

        /* UV: inverted BCD, 0xff/0x00 means not available. */
        bool uv_ok = (((~msg[15]) & 0xff) <= 0x99) &&
                     ((((~msg[16]) & 0xf0)) <= 0x90);
        if(uv_ok) {
            int uv_raw = (((~msg[15]) & 0xf0) >> 4) * 100 + ((~msg[15]) & 0x0f) * 10 +
                         (((~msg[16]) & 0xf0) >> 4);
            out->uv = uv_raw * 0.1f;
            out->fields |= BresserFieldUv;
        }
    }

    /* Wind speed is inverted BCD spread over msg[7..9]. */
    uint8_t i7 = (uint8_t)~msg[7];
    uint8_t i8 = (uint8_t)~msg[8];
    uint8_t i9 = (uint8_t)~msg[9];
    bool wind_ok = (i7 <= 0x99) && (i8 <= 0x99) && (i9 <= 0x99);
    if(wind_ok && (type == 0 || type == 1)) {
        int gust_raw = (i7 >> 4) * 100 + (i7 & 0x0f) * 10 + (i8 >> 4);
        int avg_raw = (i9 >> 4) * 100 + (i9 & 0x0f) * 10 + (i8 & 0x0f);
        int dir_raw = ((msg[10] & 0xf0) >> 4) * 100 + (msg[10] & 0x0f) * 10 +
                      ((msg[11] & 0xf0) >> 4);
        out->wind_gust_ms = gust_raw * 0.1f;
        out->wind_avg_ms = avg_raw * 0.1f;
        out->wind_dir_deg = (float)dir_raw;
        out->fields |= BresserFieldWind;
    }

    /* Rain counter, inverted BCD msg[12..14], only in rain frames. */
    if(out->frame_flags == 1 && type == 1) {
        uint8_t i12 = (uint8_t)~msg[12];
        uint8_t i13 = (uint8_t)~msg[13];
        uint8_t i14 = (uint8_t)~msg[14];
        if(i12 <= 0x99 && i13 <= 0x99 && i14 <= 0x99) {
            int rain_raw = (i12 >> 4) * 100000 + (i12 & 0x0f) * 10000 +
                           (i13 >> 4) * 1000 + (i13 & 0x0f) * 100 +
                           (i14 >> 4) * 10 + (i14 & 0x0f);
            out->rain_mm = rain_raw * 0.1f;
            out->fields |= BresserFieldRain;
        }
    }

    if(type == 3) { /* pool thermometer has no humidity */
        out->fields &= (uint8_t)~BresserFieldHumidity;
    }
    if(type == 2 || type == 4) { /* thermo/hygro and soil have no wind/UV */
        out->fields &= (uint8_t)~(BresserFieldWind | BresserFieldUv);
    }
    if(type == 4 && (out->fields & BresserFieldHumidity)) {
        static const uint8_t moisture_map[16] = {
            0, 7, 13, 20, 27, 33, 40, 47, 53, 60, 67, 73, 80, 87, 93, 99};
        if(out->humidity >= 1 && out->humidity <= 16) {
            out->soil_moisture_pct = moisture_map[out->humidity - 1];
            out->fields &= (uint8_t)~BresserFieldHumidity;
            out->fields |= BresserFieldSoilMoisture;
        }
    }

    return (out->fields != 0);
}

static bool decode_5in1(const uint8_t* msg, BresserReading* out) {
    for(unsigned col = 0; col < BRESSER_PACKET_LEN / 2; ++col) {
        if((msg[col] ^ msg[col + 13]) != 0xff) return false;
    }

    uint8_t bits_set = 0;
    for(uint8_t p = 14; p < BRESSER_PACKET_LEN; ++p) {
        uint8_t value = msg[p];
        while(value) {
            bits_set += value & 1;
            value >>= 1;
        }
    }
    if(bits_set != msg[13]) return false;

    memset(out, 0, sizeof(*out));
    out->protocol = BresserProtocol5in1;
    out->id = msg[14];
    out->sensor_type = msg[15] & 0x7f;
    out->channel = 0;
    out->startup = (msg[15] & 0x80) == 0;
    out->battery_ok = (msg[25] & 0x80) == 0;
    out->frame_flags = 0;

    if(bcd_nibbles_valid(msg[20], 2) && (msg[21] & 0x0f) <= 9) {
        int temp_raw = (msg[20] & 0x0f) + ((msg[20] & 0xf0) >> 4) * 10 +
                       (msg[21] & 0x0f) * 100;
        if(msg[25] & 0x0f) temp_raw = -temp_raw;
        out->temp_c = temp_raw * 0.1f;
        out->fields |= BresserFieldTemp;
    }

    if(bcd_nibbles_valid(msg[22], 2)) {
        out->humidity = bcd_to_u8(msg[22]);
        out->fields |= BresserFieldHumidity;
    }

    int wind_dir_raw = ((msg[17] & 0xf0) >> 4) * 225;
    int gust_raw = ((msg[17] & 0x0f) << 8) + msg[16];
    int avg_raw = (msg[18] & 0x0f) + ((msg[18] & 0xf0) >> 4) * 10 + (msg[19] & 0x0f) * 100;
    out->wind_dir_deg = wind_dir_raw * 0.1f;
    out->wind_gust_ms = gust_raw * 0.1f;
    out->wind_avg_ms = avg_raw * 0.1f;
    out->fields |= BresserFieldWind;

    if(bcd_nibbles_valid(msg[23], 2) && bcd_nibbles_valid(msg[24], 2)) {
        int rain_raw = (msg[23] & 0x0f) + ((msg[23] & 0xf0) >> 4) * 10 +
                       (msg[24] & 0x0f) * 100 + ((msg[24] & 0xf0) >> 4) * 1000;
        out->rain_mm = rain_raw * 0.1f;
        out->fields |= BresserFieldRain;
    }

    /* Professional rain gauge (type 0x39..0x3b): rain counts are 2.5 mm. */
    if(out->sensor_type >= 0x39 && out->sensor_type <= 0x3b) {
        out->rain_mm *= 2.5f;
        out->fields &= (uint8_t)~(BresserFieldHumidity | BresserFieldWind);
    }

    return (out->fields != 0);
}

BresserProtocol bresser_decode_packet(const uint8_t packet[BRESSER_PACKET_LEN], BresserReading* out) {
    if(decode_6in1(packet, out)) return BresserProtocol6in1;
    if(decode_5in1(packet, out)) return BresserProtocol5in1;
    memset(out, 0, sizeof(*out));
    return BresserProtocolNone;
}

const char* bresser_protocol_name(BresserProtocol protocol) {
    switch(protocol) {
    case BresserProtocol5in1:
        return "5-in-1";
    case BresserProtocol6in1:
        return "6-in-1";
    default:
        return "?";
    }
}

const char* bresser_sensor_type_name(BresserProtocol protocol, uint8_t sensor_type) {
    if(protocol == BresserProtocol5in1) {
        if(sensor_type >= 0x39 && sensor_type <= 0x3b) return "Rain gauge";
        return "Weather station";
    }
    switch(sensor_type) {
    case 0:
        return "Weather station";
    case 1:
        return "Weather station";
    case 2:
        return "Thermo/hygro";
    case 3:
        return "Pool sensor";
    case 4:
        return "Soil sensor";
    case 5:
        return "Leak sensor";
    default:
        return "Unknown";
    }
}
