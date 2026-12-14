#include "../bresser_protocol.h"

#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static const uint8_t frame_6in1[BRESSER_PACKET_LEN] = {
    0x5e, 0xaa, 0x18, 0x80, 0x02, 0xc3, 0x18, 0xfa, 0x8f, 0xfb, 0x27, 0x68, 0x11,
    0x84, 0x81, 0xff, 0xf0, 0x72, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
};

static const uint8_t frame_5in1[BRESSER_PACKET_LEN] = {
    0xed, 0xee, 0x46, 0xff, 0xff, 0xff, 0xef, 0x9f, 0xff, 0x8b, 0x7d, 0xeb, 0xff,
    0x12, 0x11, 0xb9, 0x00, 0x00, 0x00, 0x10, 0x60, 0x00, 0x74, 0x82, 0x14, 0x00,
};

static int frames_decoded;

static bool feed_frame_bits(
    BresserBitDecoder* decoder,
    const uint8_t* packet,
    uint32_t bit_us,
    bool invert,
    int jitter_us) {
    uint8_t frame[7 + BRESSER_PACKET_LEN];
    memset(frame, 0xaa, 5);
    frame[5] = 0x2d;
    frame[6] = 0xd4;
    memcpy(&frame[7], packet, BRESSER_PACKET_LEN);

    bool level = false;
    uint32_t run = 1;
    uint8_t out[BRESSER_PACKET_LEN];
    bool out_inverted = false;
    bool got = false;

    for(size_t byte = 0; byte < sizeof(frame); ++byte) {
        for(int bit = 7; bit >= 0; --bit) {
            bool value = (frame[byte] >> bit) & 1;
            if(invert) value = !value;
            if(value == level) {
                run++;
            } else {
                int32_t jitter = 0;
                if(jitter_us) jitter = (rand() % (jitter_us * 2 + 1)) - jitter_us;
                if(bresser_bit_decoder_feed(
                       decoder, level, run * bit_us + jitter, out, &out_inverted)) {
                    assert(!got);
                    assert(memcmp(out, packet, BRESSER_PACKET_LEN) == 0);
                    got = true;
                    frames_decoded++;
                }
                level = value;
                run = 1;
            }
        }
    }
    if(bresser_bit_decoder_feed(decoder, level, run * bit_us, out, &out_inverted)) {
        assert(!got);
        assert(memcmp(out, packet, BRESSER_PACKET_LEN) == 0);
        got = true;
        frames_decoded++;
    }
    /* Idle line, next packet starts later.  A frame may also complete here
     * when its final bits are a run of the same level. */
    if(bresser_bit_decoder_feed(decoder, level, 50000, out, &out_inverted)) {
        assert(!got);
        assert(memcmp(out, packet, BRESSER_PACKET_LEN) == 0);
        got = true;
        frames_decoded++;
    }
    return got;
}

int main(void) {
    BresserReading reading;

    /* Known 6-in-1 temperature/humidity frame. */
    BresserProtocol proto = bresser_decode_packet(frame_6in1, &reading);
    printf(
        "6in1: proto=%s id=%08lx type=%u ch=%u T=%.1f H=%u wind=%.1f/%.1f dir=%.1f UV=%.1f fields=0x%02x\n",
        bresser_protocol_name(proto),
        (unsigned long)reading.id,
        reading.sensor_type,
        reading.channel,
        (double)reading.temp_c,
        reading.humidity,
        (double)reading.wind_avg_ms,
        (double)reading.wind_gust_ms,
        (double)reading.wind_dir_deg,
        (double)reading.uv,
        reading.fields);
    assert(proto == BresserProtocol6in1);
    assert(reading.id == 0x188002c3);
    assert(reading.sensor_type == 1);
    assert(reading.channel == 0);
    assert(reading.temp_c > 11.7f && reading.temp_c < 11.9f);
    assert(reading.humidity == 81);
    assert(reading.fields & BresserFieldTemp);
    assert(reading.fields & BresserFieldHumidity);
    assert(reading.fields & BresserFieldWind);
    assert(reading.wind_gust_ms > 5.6f && reading.wind_gust_ms < 5.8f);
    assert(reading.wind_avg_ms > 3.9f && reading.wind_avg_ms < 4.1f);
    assert(reading.wind_dir_deg == 276.0f);

    /* Known 5-in-1 professional rain gauge frame. */
    proto = bresser_decode_packet(frame_5in1, &reading);
    printf(
        "5in1: proto=%s id=%02lx type=0x%02x T=%.1f rain=%.1f fields=0x%02x\n",
        bresser_protocol_name(proto),
        (unsigned long)reading.id,
        reading.sensor_type,
        (double)reading.temp_c,
        (double)reading.rain_mm,
        reading.fields);
    assert(proto == BresserProtocol5in1);
    assert(reading.id == 0x11);
    assert(reading.sensor_type == 0x39);
    assert(reading.temp_c > 5.9f && reading.temp_c < 6.1f);
    assert(reading.rain_mm > 370.4f && reading.rain_mm < 370.6f);
    assert(!(reading.fields & BresserFieldWind));
    assert(!(reading.fields & BresserFieldHumidity));

    /* Corrupted frames must be rejected. */
    uint8_t broken[BRESSER_PACKET_LEN];
    memcpy(broken, frame_6in1, sizeof(broken));
    broken[3] ^= 1;
    assert(bresser_decode_packet(broken, &reading) == BresserProtocolNone);
    memcpy(broken, frame_5in1, sizeof(broken));
    broken[20] ^= 1;
    assert(bresser_decode_packet(broken, &reading) == BresserProtocolNone);

    /* Bit stream decoding: normal/inverted, 122/124 us bits, jitter. */
    const uint32_t bit_times[] = {122, 124};
    for(size_t t = 0; t < sizeof(bit_times) / sizeof(bit_times[0]); ++t) {
        for(int invert = 0; invert < 2; ++invert) {
            BresserBitDecoder decoder = {0};
            decoder.bit_us_x10 = 1218;
            frames_decoded = 0;
            srand(1234 + t * 7 + invert);
            assert(feed_frame_bits(&decoder, frame_6in1, (unsigned long)bit_times[t], invert != 0, 4));
            assert(feed_frame_bits(&decoder, frame_5in1, (unsigned long)bit_times[t], invert != 0, 6));
            assert(frames_decoded == 2);
            printf(
                "bitstream: bit_us=%lu invert=%d -> %d frames\n",
                (unsigned long)bit_times[t],
                invert,
                frames_decoded);
        }
    }

    printf("All protocol tests passed.\n");
    return 0;
}
