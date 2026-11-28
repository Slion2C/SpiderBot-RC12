#include "spider_protocol.h"

#include <string.h>

static void wr_u16(uint8_t *p, uint16_t value) {
    p[0] = (uint8_t)(value & 0xFFu);
    p[1] = (uint8_t)((value >> 8) & 0xFFu);
}

static uint16_t rd_u16(const uint8_t *p) {
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static void store_f32_le(uint8_t *dst, float value) {
#if defined(__BYTE_ORDER__) && __BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__
    memcpy(dst, &value, 4);
#elif defined(__BYTE_ORDER__) && __BYTE_ORDER__ == __ORDER_BIG_ENDIAN__
    uint8_t tmp[4];
    memcpy(tmp, &value, 4);
    dst[0] = tmp[3];
    dst[1] = tmp[2];
    dst[2] = tmp[1];
    dst[3] = tmp[0];
#else
#error "Need a known __BYTE_ORDER__ to pack IEEE-754 little-endian floats"
#endif
}

static float load_f32_le(const uint8_t *src) {
    float value;
#if defined(__BYTE_ORDER__) && __BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__
    memcpy(&value, src, 4);
#elif defined(__BYTE_ORDER__) && __BYTE_ORDER__ == __ORDER_BIG_ENDIAN__
    uint8_t tmp[4];
    tmp[0] = src[3];
    tmp[1] = src[2];
    tmp[2] = src[1];
    tmp[3] = src[0];
    memcpy(&value, tmp, 4);
#else
#error "Need a known __BYTE_ORDER__ to pack IEEE-754 little-endian floats"
#endif
    return value;
}

uint16_t spider_crc16_ccitt(const uint8_t *data, size_t len) {
    uint16_t crc = 0xFFFFu;
    size_t i;
    int bit;
    if (data == NULL && len > 0) {
        return crc;
    }
    for (i = 0; i < len; i++) {
        crc = (uint16_t)(crc ^ ((uint16_t)data[i] << 8));
        for (bit = 0; bit < 8; bit++) {
            if (crc & 0x8000u) {
                crc = (uint16_t)((crc << 1) ^ 0x1021u);
            } else {
                crc = (uint16_t)(crc << 1);
            }
        }
    }
    return crc;
}

void spider_decoder_init(spider_decoder_t *dec) {
    memset(dec, 0, sizeof *dec);
}

static void drop_n(spider_decoder_t *dec, size_t n) {
    if (n >= dec->len) {
        dec->len = 0;
        return;
    }
    memmove(dec->buf, dec->buf + n, dec->len - n);
    dec->len -= n;
}

static int locate_magic(const uint8_t *buf, size_t len, size_t *at) {
    size_t i;
    if (len < 2) {
        return 0;
    }
    for (i = 0; i + 1 < len; i++) {
        if (buf[i] == SPIDER_MAGIC0 && buf[i + 1] == SPIDER_MAGIC1) {
            *at = i;
            return 1;
        }
    }
    return 0;
}

static size_t pump(spider_decoder_t *dec, spider_frame_fn fn, void *user) {
    size_t found = 0;
    for (;;) {
        size_t at = 0;
        uint8_t msg_id;
        uint16_t seq;
        uint16_t length;
        size_t total;
        uint16_t expect;
        uint16_t crc;
        uint16_t gap;
        if (!locate_magic(dec->buf, dec->len, &at)) {
            if (dec->len > 0 && dec->buf[dec->len - 1] == SPIDER_MAGIC0) {
                dec->buf[0] = SPIDER_MAGIC0;
                dec->len = 1;
            } else {
                dec->len = 0;
            }
            break;
        }
        if (at > 0) {
            drop_n(dec, at);
        }
        if (dec->len < 9) {
            break;
        }
        msg_id = dec->buf[2];
        seq = rd_u16(dec->buf + 3);
        length = rd_u16(dec->buf + 5);
        if (length > SPIDER_MAX_PAYLOAD) {
            dec->crc_failures++;
            drop_n(dec, 1);
            continue;
        }
        total = 7u + (size_t)length + 2u;
        if (dec->len < total) {
            break;
        }
        expect = spider_crc16_ccitt(dec->buf, total - 2u);
        crc = rd_u16(dec->buf + (total - 2u));
        if (crc != expect) {
            dec->crc_failures++;
            drop_n(dec, 1);
            continue;
        }
        if (dec->has_seq[msg_id]) {
            gap = (uint16_t)(seq - dec->last_seq[msg_id] - 1u);
            if (gap > 0 && gap < 1000) {
                dec->dropped += gap;
            }
        }
        dec->has_seq[msg_id] = 1;
        dec->last_seq[msg_id] = seq;
        dec->frames++;
        found++;
        if (fn != NULL) {
            fn(msg_id, seq, dec->buf + 7, length, user);
        }
        drop_n(dec, total);
    }
    return found;
}

size_t spider_decoder_feed(spider_decoder_t *dec, const uint8_t *data, size_t n,
                           spider_frame_fn fn, void *user) {
    size_t found = 0;
    if (dec == NULL) {
        return 0;
    }
    if (data == NULL) {
        n = 0;
    }
    while (n > 0) {
        size_t room = SPIDER_DECODER_CAP - dec->len;
        size_t take;
        if (room == 0) {
            /* A legal frame is at most SPIDER_DECODER_CAP bytes, so a full
               buffer means the previous pump could not resync. Drop one. */
            dec->crc_failures++;
            drop_n(dec, 1);
            found += pump(dec, fn, user);
            continue;
        }
        take = n < room ? n : room;
        memcpy(dec->buf + dec->len, data, take);
        dec->len += take;
        data += take;
        n -= take;
        found += pump(dec, fn, user);
    }
    return found;
}

size_t spider_pack_frame(uint8_t *out, size_t cap, uint8_t msg_id, uint16_t seq,
                         const uint8_t *payload, uint16_t length) {
    size_t total;
    uint16_t crc;
    if (out == NULL || length > SPIDER_MAX_PAYLOAD) {
        return 0;
    }
    if (length > 0 && payload == NULL) {
        return 0;
    }
    total = 7u + (size_t)length + 2u;
    if (cap < total) {
        return 0;
    }
    out[0] = SPIDER_MAGIC0;
    out[1] = SPIDER_MAGIC1;
    out[2] = msg_id;
    wr_u16(out + 3, seq);
    wr_u16(out + 5, length);
    if (length > 0) {
        memcpy(out + 7, payload, length);
    }
    crc = spider_crc16_ccitt(out, total - 2u);
    wr_u16(out + (total - 2u), crc);
    return total;
}

size_t spider_pack_velocity(uint8_t *out, size_t cap, uint16_t seq,
                            float vx, float vy, float wz) {
    uint8_t payload[12];
    store_f32_le(payload, vx);
    store_f32_le(payload + 4, vy);
    store_f32_le(payload + 8, wz);
    return spider_pack_frame(out, cap, SPIDER_MSG_COMMAND_VEL, seq, payload, 12);
}

size_t spider_pack_morph(uint8_t *out, size_t cap, uint16_t seq, uint8_t code) {
    uint8_t payload[1];
    if (code < SPIDER_MORPH_HEXAPOD_WALK || code > SPIDER_MORPH_WAVE_GREET) {
        return 0;
    }
    payload[0] = code;
    return spider_pack_frame(out, cap, SPIDER_MSG_MORPH_REQ, seq, payload, 1);
}

size_t spider_pack_fault(uint8_t *out, size_t cap, uint16_t seq,
                         uint8_t code, uint8_t enable) {
    uint8_t payload[2];
    if (code == SPIDER_FAULT_CLEAR) {
        payload[0] = 0;
        payload[1] = 0;
    } else if (code >= SPIDER_FAULT_FOOT_DROPOUT && code <= SPIDER_FAULT_LOW_BATTERY) {
        payload[0] = code;
        payload[1] = enable ? 1u : 0u;
    } else {
        return 0;
    }
    return spider_pack_frame(out, cap, SPIDER_MSG_FAULT_INJECT, seq, payload, 2);
}

size_t spider_pack_mission(uint8_t *out, size_t cap, uint16_t seq, uint8_t action) {
    uint8_t payload[1];
    if (action > SPIDER_MISSION_ESTOP) {
        return 0;
    }
    payload[0] = action;
    return spider_pack_frame(out, cap, SPIDER_MSG_MISSION_CTRL, seq, payload, 1);
}

size_t spider_pack_heartbeat(uint8_t *out, size_t cap, uint16_t seq, uint32_t time_ms) {
    uint8_t payload[4];
    payload[0] = (uint8_t)(time_ms & 0xFFu);
    payload[1] = (uint8_t)((time_ms >> 8) & 0xFFu);
    payload[2] = (uint8_t)((time_ms >> 16) & 0xFFu);
    payload[3] = (uint8_t)((time_ms >> 24) & 0xFFu);
    return spider_pack_frame(out, cap, SPIDER_MSG_HEARTBEAT, seq, payload, 4);
}

int spider_decode_velocity(const uint8_t *payload, uint16_t length,
                           float *vx, float *vy, float *wz) {
    if (payload == NULL || vx == NULL || vy == NULL || wz == NULL || length < 12) {
        return 0;
    }
    *vx = load_f32_le(payload);
    *vy = load_f32_le(payload + 4);
    *wz = load_f32_le(payload + 8);
    return 1;
}

int spider_decode_morph(const uint8_t *payload, uint16_t length, uint8_t *code) {
    if (payload == NULL || code == NULL || length < 1) {
        return 0;
    }
    if (payload[0] < SPIDER_MORPH_HEXAPOD_WALK || payload[0] > SPIDER_MORPH_WAVE_GREET) {
        return 0;
    }
    *code = payload[0];
    return 1;
}

int spider_decode_fault(const uint8_t *payload, uint16_t length,
                        uint8_t *code, uint8_t *enable) {
    if (payload == NULL || code == NULL || enable == NULL || length < 2) {
        return 0;
    }
    if (payload[0] > SPIDER_FAULT_LOW_BATTERY) {
        return 0;
    }
    *code = payload[0];
    *enable = payload[1] ? 1u : 0u;
    return 1;
}

int spider_decode_mission(const uint8_t *payload, uint16_t length, uint8_t *action) {
    if (payload == NULL || action == NULL || length < 1) {
        return 0;
    }
    if (payload[0] > SPIDER_MISSION_ESTOP) {
        return 0;
    }
    *action = payload[0];
    return 1;
}

int spider_decode_heartbeat(const uint8_t *payload, uint16_t length, uint32_t *time_ms) {
    if (payload == NULL || time_ms == NULL || length < 4) {
        return 0;
    }
    *time_ms = (uint32_t)payload[0]
        | ((uint32_t)payload[1] << 8)
        | ((uint32_t)payload[2] << 16)
        | ((uint32_t)payload[3] << 24);
    return 1;
}
