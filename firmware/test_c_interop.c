/* Host CLI for the C99 firmware reference.
   --self-test
   --decode-stdin    u32le chunk_count, then u32le len + bytes per chunk
   --emit-samples    raw concatenation of the fixed sample list
   Sample list (same order as tests/test_c_firmware_interop.py):
     vel 7 (0.2, -0.1, 0.5), morph 4 WHEEL, fault 1 low_battery on,
     fault 4 clear, mission 1 estop, heartbeat 1 time 10,
     morph 2 HEX, morph 3 CRAWL, morph 5 SENTRY, morph 6 WAVE,
     mission 8 start, mission 9 stop, fault 10 depth_blackout off,
     fault 11 foot_sensor_dropout on, vel 12 zeros, mission 13 hunt.
*/

#include "spider_kinematics.h"
#include "spider_protocol.h"
#include "spider_watchdog.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#ifdef _WIN32
#include <fcntl.h>
#include <io.h>
#endif

#define CHECK(cond, name) do { \
    if (!(cond)) { \
        fprintf(stderr, "FAIL %s\n", (name)); \
        return 1; \
    } \
} while (0)

typedef struct one_frame {
    uint8_t msg;
    uint16_t seq;
    uint16_t length;
    uint8_t payload[16];
} one_frame;

typedef struct bag {
    unsigned count;
    one_frame frames[8];
} bag;

static spider_decoder_t g_dec;

static void on_bag(uint8_t msg_id, uint16_t seq, const uint8_t *payload,
                   uint16_t length, void *user) {
    bag *out = (bag *)user;
    one_frame *frame;
    uint16_t ncopy;
    if (out->count >= 8) {
        out->count++;
        return;
    }
    frame = &out->frames[out->count];
    out->count++;
    frame->msg = msg_id;
    frame->seq = seq;
    frame->length = length;
    ncopy = length > 16 ? 16 : length;
    if (ncopy > 0) {
        memcpy(frame->payload, payload, ncopy);
    }
}

static int push(size_t cap, size_t *used, size_t wrote) {
    if (wrote == 0 || *used > cap || wrote > cap - *used) {
        return -1;
    }
    *used += wrote;
    return 0;
}

/* Fixed sample list shared with tests/test_c_firmware_interop.py. */
static size_t build_samples(uint8_t *out, size_t cap) {
    size_t n = 0;
    if (push(cap, &n, spider_pack_velocity(out + n, cap - n, 7, 0.2f, -0.1f, 0.5f))
        || push(cap, &n, spider_pack_morph(out + n, cap - n, 4, SPIDER_MORPH_WHEEL_ROVER))
        || push(cap, &n, spider_pack_fault(out + n, cap - n, 1, SPIDER_FAULT_LOW_BATTERY, 1))
        || push(cap, &n, spider_pack_fault(out + n, cap - n, 4, SPIDER_FAULT_CLEAR, 0))
        || push(cap, &n, spider_pack_mission(out + n, cap - n, 1, SPIDER_MISSION_ESTOP))
        || push(cap, &n, spider_pack_heartbeat(out + n, cap - n, 1, 10))
        || push(cap, &n, spider_pack_morph(out + n, cap - n, 2, SPIDER_MORPH_HEXAPOD_WALK))
        || push(cap, &n, spider_pack_morph(out + n, cap - n, 3, SPIDER_MORPH_STEALTH_CRAWL))
        || push(cap, &n, spider_pack_morph(out + n, cap - n, 5, SPIDER_MORPH_SENTRY_GIMBAL))
        || push(cap, &n, spider_pack_morph(out + n, cap - n, 6, SPIDER_MORPH_WAVE_GREET))
        || push(cap, &n, spider_pack_mission(out + n, cap - n, 8, SPIDER_MISSION_START))
        || push(cap, &n, spider_pack_mission(out + n, cap - n, 9, SPIDER_MISSION_STOP))
        || push(cap, &n, spider_pack_fault(out + n, cap - n, 10, SPIDER_FAULT_DEPTH_BLACKOUT, 0))
        || push(cap, &n, spider_pack_fault(out + n, cap - n, 11, SPIDER_FAULT_FOOT_DROPOUT, 1))
        || push(cap, &n, spider_pack_velocity(out + n, cap - n, 12, 0.0f, 0.0f, 0.0f))
        || push(cap, &n, spider_pack_mission(out + n, cap - n, 13, SPIDER_MISSION_HUNT))) {
        return 0;
    }
    return n;
}

static int self_test(void) {
    static uint8_t samples[1024];
    static uint8_t frame[64];
    static uint8_t blob[128];
    bag got;
    size_t n;
    size_t i;
    float vx;
    float vy;
    float wz;
    uint8_t code;
    uint8_t enable;
    uint8_t action;
    uint32_t time_ms;
    spider_watchdog_t wd;
    spider_cycle_monitor_t mon;
    spider_cycle_timing_t timing;
    const char *digits = "123456789";

    CHECK(spider_crc16_ccitt((const uint8_t *)digits, 9) == 0x29B1u, "crc vector");

    n = spider_pack_velocity(frame, sizeof frame, 7, 0.2f, -0.1f, 0.5f);
    CHECK(n == 21, "vel size");
    CHECK(spider_decode_velocity(frame + 7, 12, &vx, &vy, &wz), "vel decode");
    CHECK(vx == 0.2f && vy == -0.1f && wz == 0.5f, "vel values");

    memset(&got, 0, sizeof got);
    spider_decoder_init(&g_dec);
    CHECK(spider_decoder_feed(&g_dec, frame, 5, on_bag, &got) == 0, "half count");
    CHECK(got.count == 0 && g_dec.frames == 0, "half held");
    CHECK(spider_decoder_feed(&g_dec, frame + 5, n - 5, on_bag, &got) == 1, "half rest");
    CHECK(got.count == 1 && got.frames[0].msg == SPIDER_MSG_COMMAND_VEL, "half id");
    CHECK(got.frames[0].seq == 7 && got.frames[0].length == 12, "half seq");

    frame[8] ^= 0xFFu;
    memset(&got, 0, sizeof got);
    spider_decoder_init(&g_dec);
    spider_decoder_feed(&g_dec, frame, n, on_bag, &got);
    CHECK(got.count == 0 && g_dec.crc_failures == 1 && g_dec.frames == 0, "bad crc");

    n = spider_pack_heartbeat(blob, sizeof blob, 1, 10);
    n += spider_pack_heartbeat(blob + n, sizeof blob - n, 4, 11);
    memset(&got, 0, sizeof got);
    spider_decoder_init(&g_dec);
    CHECK(spider_decoder_feed(&g_dec, blob, n, on_bag, &got) == 2, "sticky");
    CHECK(g_dec.dropped == 2 && g_dec.frames == 2, "seq gap");
    CHECK(spider_decode_heartbeat(got.frames[1].payload, got.frames[1].length, &time_ms), "hb");
    CHECK(time_ms == 11, "hb time");

    n = spider_pack_morph(frame, sizeof frame, 3, SPIDER_MORPH_STEALTH_CRAWL);
    blob[0] = 0x00;
    blob[1] = 0xAA;
    blob[2] = 0x11;
    memcpy(blob + 3, frame, n);
    memset(&got, 0, sizeof got);
    spider_decoder_init(&g_dec);
    CHECK(spider_decoder_feed(&g_dec, blob, n + 3, on_bag, &got) == 1, "resync");
    CHECK(spider_decode_morph(got.frames[0].payload, got.frames[0].length, &code), "morph");
    CHECK(code == SPIDER_MORPH_STEALTH_CRAWL, "morph code");

    memset(&got, 0, sizeof got);
    spider_decoder_init(&g_dec);
    CHECK(spider_decoder_feed(&g_dec, frame, 1, on_bag, &got) == 0, "split magic hold");
    CHECK(spider_decoder_feed(&g_dec, frame + 1, n - 1, on_bag, &got) == 1, "split magic rest");

    {
        uint8_t over[9] = {0xAA, 0x55, 0x10, 0x01, 0x00, 0x01, 0x20, 0x00, 0x00};
        spider_decoder_init(&g_dec);
        spider_decoder_feed(&g_dec, over, sizeof over, on_bag, &got);
        CHECK(g_dec.crc_failures == 1 && g_dec.frames == 0, "oversize length");
    }

    n = spider_pack_fault(frame, sizeof frame, 4, SPIDER_FAULT_CLEAR, 1);
    CHECK(spider_decode_fault(frame + 7, 2, &code, &enable), "fault clear");
    CHECK(code == 0 && enable == 0, "clear bytes");
    n = spider_pack_mission(frame, sizeof frame, 1, SPIDER_MISSION_ESTOP);
    CHECK(spider_decode_mission(frame + 7, 1, &action) && action == SPIDER_MISSION_ESTOP, "estop");
    n = spider_pack_mission(frame, sizeof frame, 13, SPIDER_MISSION_HUNT);
    CHECK(n == 10, "hunt size");
    CHECK(frame[7] == 3u, "hunt payload");
    CHECK(spider_decode_mission(frame + 7, 1, &action) && action == SPIDER_MISSION_HUNT, "hunt");
    CHECK(spider_pack_morph(frame, sizeof frame, 1, 9) == 0, "bad morph");
    CHECK(spider_pack_fault(frame, sizeof frame, 1, 9, 1) == 0, "bad fault");
    CHECK(spider_pack_mission(frame, sizeof frame, 1, 9) == 0, "bad mission");

    n = build_samples(samples, sizeof samples);
    CHECK(n > 0, "samples");
    spider_decoder_init(&g_dec);
    for (i = 0; i < n; i++) {
        spider_decoder_feed(&g_dec, samples + i, 1, NULL, NULL);
    }
    CHECK(g_dec.frames == 16 && g_dec.crc_failures == 0 && g_dec.dropped == 21, "sample stats");

    spider_watchdog_init(&wd, 0.5);
    CHECK(!spider_watchdog_expired(&wd, 1000.0), "unarmed");
    spider_watchdog_feed(&wd, 10.0);
    CHECK(!spider_watchdog_expired(&wd, 10.4), "inside window");
    CHECK(!spider_watchdog_expired(&wd, 10.5), "exact timeout");
    CHECK(spider_watchdog_expired(&wd, 10.6), "expired");
    CHECK(spider_watchdog_speed_scale(&wd) == 1.0, "scale idle");
    spider_watchdog_set_soc(&wd, 0.07);
    CHECK(spider_watchdog_speed_scale(&wd) == 0.25, "low soc");
    spider_watchdog_set_soc(&wd, 0.08);
    CHECK(spider_watchdog_speed_scale(&wd) == 1.0, "soc edge");
    spider_watchdog_set_soc(&wd, 1.0);
    spider_watchdog_set_fault(&wd, SPIDER_FAULT_BIT_LOW_BATTERY, 1);
    CHECK(spider_watchdog_speed_scale(&wd) == 0.25, "low battery");
    spider_watchdog_set_thermal(&wd, 1, 0);
    CHECK(spider_watchdog_speed_scale(&wd) == 0.25, "alarm keeps battery scale");
    spider_watchdog_clear_faults(&wd);
    CHECK(spider_watchdog_speed_scale(&wd) == 0.7, "temp alarm");
    spider_watchdog_set_thermal(&wd, 1, 1);
    CHECK(spider_watchdog_speed_scale(&wd) == 0.4, "temp limit");
    spider_watchdog_set_thermal(&wd, 0, 0);
    spider_watchdog_set_fault(&wd, SPIDER_FAULT_BIT_FOOT_DROPOUT, 1);
    spider_watchdog_set_fault(&wd, SPIDER_FAULT_BIT_DEPTH_BLACKOUT, 1);
    CHECK(spider_watchdog_speed_scale(&wd) == 1.0, "foot and depth do not scale");

    spider_cycle_init(&mon, 0.008);
    spider_cycle_timing(&mon, &timing);
    CHECK(timing.avg_ms == 0.0 && timing.overrun_count == 0, "cycle empty");
    spider_cycle_note(&mon, 0.011);
    spider_cycle_note(&mon, 0.008);
    spider_cycle_note(&mon, -1.0);
    spider_cycle_timing(&mon, &timing);
    CHECK(timing.overrun_count == 1, "cycle overrun");
    CHECK(timing.max_ms > 10.9 && timing.max_ms < 11.1, "cycle peak");
    CHECK(timing.jitter_ms > 7.9 && timing.jitter_ms < 8.1, "cycle jitter");

    {
        spider_kinematics_cfg_t kcfg;
        float feet_world[SPIDER_NUM_LEGS][3];
        float q_all[SPIDER_NUM_LEGS][SPIDER_NUM_JOINTS];
        float ankles[SPIDER_NUM_LEGS];
        float body_pos[3] = {0.0f, 0.0f, 0.117f};
        float body_rpy[3] = {0.0f, 0.0f, 0.0f};
        float bad_pt[3];
        float q_one[3];
        float wl = 0.0f;
        float wr = 0.0f;
        unsigned leg;

        spider_kinematics_default(&kcfg);
        for (leg = 0; leg < SPIDER_NUM_LEGS; leg++) {
            float neutral_b[3];
            float leg_pt[3];
            float fk_pt[3];
            CHECK(spider_leg_neutral(leg, &kcfg, neutral_b), "neutral");
            CHECK(spider_body_to_leg(neutral_b, leg, &kcfg, leg_pt), "b2l");
            CHECK(spider_leg_inverse(leg_pt, &kcfg, 0.0f, q_one) == SPIDER_IK_OK, "ik ok");
            spider_leg_forward(q_one, kcfg.coxa_m, kcfg.femur_m, kcfg.tibia_m, fk_pt);
            CHECK(fabsf(fk_pt[0] - leg_pt[0]) < 1e-5f
                  && fabsf(fk_pt[1] - leg_pt[1]) < 1e-5f
                  && fabsf(fk_pt[2] - leg_pt[2]) < 1e-5f, "fk-ik roundtrip");
            feet_world[leg][0] = neutral_b[0];
            feet_world[leg][1] = neutral_b[1];
            feet_world[leg][2] = 0.0f;
        }
        CHECK(spider_pose_solve_6legs(feet_world, NULL, NULL, body_pos, body_rpy,
                                      &kcfg, q_all, ankles) == SPIDER_IK_OK, "pose 6legs");

        bad_pt[0] = 0.020f;
        bad_pt[1] = 0.0f;
        bad_pt[2] = -0.10f;
        CHECK(spider_leg_inverse(bad_pt, &kcfg, 0.0f, q_one) == SPIDER_IK_HIP_EXCLUSION, "ik hip excl");

        bad_pt[0] = 0.35f;
        bad_pt[1] = 0.0f;
        bad_pt[2] = 0.0f;
        CHECK(spider_leg_inverse(bad_pt, &kcfg, 0.0f, q_one) == SPIDER_IK_UNREACHABLE, "ik unreachable");

        bad_pt[0] = 0.05f;
        bad_pt[1] = 0.12f;
        bad_pt[2] = -0.08f;
        CHECK(spider_leg_inverse(bad_pt, &kcfg, 0.0f, q_one) == SPIDER_IK_JOINT_LIMIT, "ik joint limit");

        spider_wheel_differential(0.75f, 0.0f, &kcfg, &wl, &wr);
        CHECK(fabsf(wl - 37.5f) < 1e-4f && fabsf(wr - 37.5f) < 1e-4f, "wheel straight");
        spider_wheel_differential(2.0f, 0.0f, &kcfg, &wl, &wr);
        CHECK(fabsf(wl - 80.0f) < 1e-4f && fabsf(wr - 80.0f) < 1e-4f, "wheel clamp");
    }

    printf("SELF-TEST PASS\n");
    return 0;
}

static int set_binary_stdin(void) {
#ifdef _WIN32
    return _setmode(_fileno(stdin), _O_BINARY) == -1 ? -1 : 0;
#else
    return 0;
#endif
}

static int set_binary_stdout(void) {
#ifdef _WIN32
    return _setmode(_fileno(stdout), _O_BINARY) == -1 ? -1 : 0;
#else
    return 0;
#endif
}

static int read_full(uint8_t *dst, size_t n) {
    while (n > 0) {
        size_t got = fread(dst, 1, n, stdin);
        if (got == 0) {
            return -1;
        }
        dst += got;
        n -= got;
    }
    return 0;
}

static uint32_t load_u32(const uint8_t *p) {
    return (uint32_t)p[0]
        | ((uint32_t)p[1] << 8)
        | ((uint32_t)p[2] << 16)
        | ((uint32_t)p[3] << 24);
}

typedef struct text_sink {
    char buf[512 * 1024];
    size_t len;
    unsigned count;
    int overflow;
} text_sink;

static void sink_add(text_sink *sink, const char *text) {
    size_t n = strlen(text);
    if (sink->len + n >= sizeof sink->buf) {
        sink->overflow = 1;
        return;
    }
    memcpy(sink->buf + sink->len, text, n);
    sink->len += n;
}

static void on_text(uint8_t msg_id, uint16_t seq, const uint8_t *payload,
                    uint16_t length, void *user) {
    text_sink *sink = (text_sink *)user;
    char prefix[32];
    uint16_t i;
    sink->count++;
    sprintf(prefix, "%02x %u ", msg_id, (unsigned)seq);
    sink_add(sink, prefix);
    if (length == 0) {
        sink_add(sink, "-\n");
        return;
    }
    for (i = 0; i < length; i++) {
        char hex[3];
        sprintf(hex, "%02x", payload[i]);
        sink_add(sink, hex);
    }
    sink_add(sink, "\n");
}

static int decode_stdin(void) {
    uint8_t count_bytes[4];
    uint8_t len_bytes[4];
    static uint8_t chunk[65536];
    static text_sink sink;
    uint32_t chunks;
    uint32_t i;
    if (set_binary_stdin() != 0) {
        fprintf(stderr, "stdin binary mode failed\n");
        return 1;
    }
    if (read_full(count_bytes, 4) != 0) {
        fprintf(stderr, "missing chunk count\n");
        return 1;
    }
    chunks = load_u32(count_bytes);
    if (chunks > 64u) {
        fprintf(stderr, "too many chunks\n");
        return 1;
    }
    spider_decoder_init(&g_dec);
    for (i = 0; i < chunks; i++) {
        uint32_t len;
        if (read_full(len_bytes, 4) != 0) {
            fprintf(stderr, "missing chunk length\n");
            return 1;
        }
        len = load_u32(len_bytes);
        if (len > 65536u) {
            fprintf(stderr, "chunk too large\n");
            return 1;
        }
        if (len > 0 && read_full(chunk, len) != 0) {
            fprintf(stderr, "short chunk\n");
            return 1;
        }
        memset(&sink, 0, sizeof sink);
        spider_decoder_feed(&g_dec, chunk, len, on_text, &sink);
        if (sink.overflow) {
            fprintf(stderr, "decode text overflow\n");
            return 1;
        }
        printf("CHUNK %u %u\n", i, sink.count);
        if (sink.len > 0) {
            fwrite(sink.buf, 1, sink.len, stdout);
        }
    }
    printf("STATS %u %u %u\n", g_dec.crc_failures, g_dec.frames, g_dec.dropped);
    return 0;
}

static int emit_samples(void) {
    static uint8_t samples[1024];
    size_t n = build_samples(samples, sizeof samples);
    if (n == 0) {
        fprintf(stderr, "sample pack failed\n");
        return 1;
    }
    if (set_binary_stdout() != 0) {
        fprintf(stderr, "stdout binary mode failed\n");
        return 1;
    }
    if (fwrite(samples, 1, n, stdout) != n) {
        fprintf(stderr, "emit write failed\n");
        return 1;
    }
    return 0;
}

static int kinematics_dump(void) {
    spider_kinematics_cfg_t kcfg;
    float feet_world[SPIDER_NUM_LEGS][3];
    float normals[SPIDER_NUM_LEGS][3];
    float susp[SPIDER_NUM_LEGS] = {-0.002f, 0.001f, -0.003f, 0.0f, -0.0015f, 0.0005f};
    float body_pos[3] = {0.014f, -0.009f, 0.112f};
    float body_rpy[3] = {0.07f, -0.08f, 0.13f};
    float q_all[SPIDER_NUM_LEGS][SPIDER_NUM_JOINTS];
    float ankles[SPIDER_NUM_LEGS];
    float fold_q[SPIDER_NUM_LEGS][SPIDER_NUM_JOINTS];
    unsigned leg;
    spider_ik_status_t st;

    spider_kinematics_default(&kcfg);
    for (leg = 0; leg < SPIDER_NUM_LEGS; leg++) {
        float nb[3];
        spider_leg_neutral(leg, &kcfg, nb);
        printf("NEUTRAL %u %.7f %.7f %.7f\n", leg, nb[0], nb[1], nb[2]);
        feet_world[leg][0] = nb[0] + 0.005f * (float)((int)leg - 2);
        feet_world[leg][1] = nb[1] - 0.003f * (float)((int)leg - 3);
        feet_world[leg][2] = 0.004f * (float)((int)(leg % 3) - 1);
        normals[leg][0] = 0.05f;
        normals[leg][1] = -0.04f;
        normals[leg][2] = 0.9979479f;
    }

    st = spider_pose_solve_6legs(feet_world, normals, susp, body_pos, body_rpy,
                                 &kcfg, q_all, ankles);
    if (st != SPIDER_IK_OK) {
        fprintf(stderr, "pose solve failed: %d\n", (int)st);
        return 1;
    }
    for (leg = 0; leg < SPIDER_NUM_LEGS; leg++) {
        float sole_b[3];
        spider_foot_body(leg, q_all[leg], ankles[leg], 0.03f, susp[leg], 1, &kcfg, sole_b);
        printf("POSE %u %.7f %.7f %.7f %.7f %.7f %.7f %.7f\n",
               leg, q_all[leg][0], q_all[leg][1], q_all[leg][2], ankles[leg],
               sole_b[0], sole_b[1], sole_b[2]);
    }

    spider_fold_targets(&kcfg, fold_q);
    for (leg = 0; leg < SPIDER_NUM_LEGS; leg++) {
        printf("FOLD %u %.7f %.7f %.7f\n",
               leg, fold_q[leg][0], fold_q[leg][1], fold_q[leg][2]);
    }

    {
        static const float wheel_cases[3][2] = {
            {0.75f, 0.0f},
            {0.35f, 1.4f},
            {-1.20f, -2.0f}
        };
        unsigned i;
        for (i = 0; i < 3u; i++) {
            float wl = 0.0f;
            float wr = 0.0f;
            spider_wheel_differential(wheel_cases[i][0], wheel_cases[i][1], &kcfg, &wl, &wr);
            printf("WHEEL %u %.7f %.7f\n", i, wl, wr);
        }
    }
    return 0;
}

int main(int argc, char **argv) {
    if (argc == 2 && strcmp(argv[1], "--self-test") == 0) {
        return self_test();
    }
    if (argc == 2 && strcmp(argv[1], "--decode-stdin") == 0) {
        return decode_stdin();
    }
    if (argc == 2 && strcmp(argv[1], "--emit-samples") == 0) {
        return emit_samples();
    }
    if (argc == 2 && strcmp(argv[1], "--kinematics-dump") == 0) {
        return kinematics_dump();
    }
    fprintf(stderr, "usage: test_c_interop --self-test|--decode-stdin|--emit-samples|--kinematics-dump\n");
    return 2;
}
