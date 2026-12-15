#ifndef SPIDER_PROTOCOL_H
#define SPIDER_PROTOCOL_H

/* Byte-identical with lib/embedded_protocol.py. No malloc. */

#include <stddef.h>
#include <stdint.h>

#define SPIDER_MAGIC0 0xAAu
#define SPIDER_MAGIC1 0x55u
#define SPIDER_MAX_PAYLOAD 8192u
#define SPIDER_DECODER_CAP (7u + SPIDER_MAX_PAYLOAD + 2u)

#define SPIDER_MSG_TELEMETRY_SUMMARY 0x01u
#define SPIDER_MSG_CAMERA_CHUNK 0x02u
#define SPIDER_MSG_COMMAND_VEL 0x10u
#define SPIDER_MSG_MORPH_REQ 0x11u
#define SPIDER_MSG_FAULT_INJECT 0x12u
#define SPIDER_MSG_MISSION_CTRL 0x13u
#define SPIDER_MSG_HEARTBEAT 0x20u

#define SPIDER_MORPH_HEXAPOD_WALK 1u
#define SPIDER_MORPH_WHEEL_ROVER 2u
#define SPIDER_MORPH_STEALTH_CRAWL 3u
#define SPIDER_MORPH_SENTRY_GIMBAL 4u
#define SPIDER_MORPH_WAVE_GREET 5u

#define SPIDER_FAULT_CLEAR 0u
#define SPIDER_FAULT_FOOT_DROPOUT 1u
#define SPIDER_FAULT_DEPTH_BLACKOUT 2u
#define SPIDER_FAULT_LOW_BATTERY 3u

#define SPIDER_MISSION_STOP 0u
#define SPIDER_MISSION_START 1u
#define SPIDER_MISSION_ESTOP 2u
#define SPIDER_MISSION_HUNT 3u

typedef struct spider_decoder {
    uint8_t buf[SPIDER_DECODER_CAP];
    size_t len;
    uint32_t crc_failures;
    uint32_t frames;
    uint32_t dropped;
    uint16_t last_seq[256];
    uint8_t has_seq[256];
} spider_decoder_t;

/* payload is valid only until fn returns. fn must not re-enter feed. */
typedef void (*spider_frame_fn)(uint8_t msg_id, uint16_t seq,
                                const uint8_t *payload, uint16_t length,
                                void *user);

uint16_t spider_crc16_ccitt(const uint8_t *data, size_t len);

void spider_decoder_init(spider_decoder_t *dec);
size_t spider_decoder_feed(spider_decoder_t *dec, const uint8_t *data, size_t n,
                           spider_frame_fn fn, void *user);

/* Return the frame size, or 0 when the arguments or buffer do not fit. */
size_t spider_pack_frame(uint8_t *out, size_t cap, uint8_t msg_id, uint16_t seq,
                         const uint8_t *payload, uint16_t length);
size_t spider_pack_velocity(uint8_t *out, size_t cap, uint16_t seq,
                            float vx, float vy, float wz);
size_t spider_pack_morph(uint8_t *out, size_t cap, uint16_t seq, uint8_t code);
size_t spider_pack_fault(uint8_t *out, size_t cap, uint16_t seq,
                         uint8_t code, uint8_t enable);
size_t spider_pack_mission(uint8_t *out, size_t cap, uint16_t seq, uint8_t action);
size_t spider_pack_heartbeat(uint8_t *out, size_t cap, uint16_t seq, uint32_t time_ms);

int spider_decode_velocity(const uint8_t *payload, uint16_t length,
                           float *vx, float *vy, float *wz);
int spider_decode_morph(const uint8_t *payload, uint16_t length, uint8_t *code);
int spider_decode_fault(const uint8_t *payload, uint16_t length,
                        uint8_t *code, uint8_t *enable);
int spider_decode_mission(const uint8_t *payload, uint16_t length, uint8_t *action);
int spider_decode_heartbeat(const uint8_t *payload, uint16_t length, uint32_t *time_ms);

#endif
