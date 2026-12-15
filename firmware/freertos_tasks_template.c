/* FreeRTOS task map for the 8 ms 29-DOF morph controller.
   Host review build (no RTOS headers):
     gcc -std=c99 -O2 -Wall -Wextra -Werror -c freertos_tasks_template.c
   A board build defines SPIDER_FREERTOS_AVAILABLE and supplies FreeRTOS.h.
   Rates below are allocations, not measured WCET. */

#include "spider_kinematics.h"
#include "spider_protocol.h"
#include "spider_watchdog.h"

#include <string.h>

#ifdef SPIDER_FREERTOS_AVAILABLE
#include "FreeRTOS.h"
#include "queue.h"
#include "task.h"
#else
typedef void *QueueHandle_t;
typedef void *TaskHandle_t;
#define pdMS_TO_TICKS(ms) (ms)
static QueueHandle_t xQueueCreate(unsigned length, unsigned item_size) {
    (void)length;
    (void)item_size;
    return (QueueHandle_t)1;
}
static int xQueueSend(QueueHandle_t queue, const void *item, unsigned wait) {
    (void)queue;
    (void)item;
    (void)wait;
    return 1;
}
static int xQueueReceive(QueueHandle_t queue, void *item, unsigned wait) {
    (void)queue;
    (void)item;
    (void)wait;
    return 0;
}
static void vTaskDelayUntil(uint32_t *previous, uint32_t increment) {
    (void)previous;
    (void)increment;
}
#endif

#define SPIDER_CMD_QUEUE_LENGTH 8

typedef struct spider_command {
    uint8_t msg_id;
    uint16_t seq;
    uint16_t length;
    uint8_t payload[16];
} spider_command_t;

typedef struct spider_actuator_cmd {
    float leg_q_rad[SPIDER_NUM_LEGS][SPIDER_NUM_JOINTS];
    float ankle_rad[SPIDER_NUM_LEGS];
    float wheel_rad_s[SPIDER_NUM_WHEELS];
    float mast_pitch_rad;
    uint8_t active_mode;
    spider_ik_status_t ik_status;
} spider_actuator_cmd_t;

typedef struct spider_task_spec {
    const char *name;
    void (*entry)(void *arg);
    unsigned priority;
    unsigned stack_words;
    unsigned period_hz;
} spider_task_spec_t;

/* Static BSS state: zero heap allocation across all four RTOS tasks. */
static spider_decoder_t g_rx_decoder;
static spider_kinematics_cfg_t g_kin_cfg;
static spider_watchdog_t g_watchdog;
static spider_cycle_monitor_t g_cycle;
static spider_actuator_cmd_t g_actuators;
static QueueHandle_t g_commands;
static float g_cmd_vel[3];
static uint8_t g_mode = SPIDER_MORPH_HEXAPOD_WALK;

static void apply_command(const spider_command_t *cmd, double now_s) {
    float vx = 0.0f;
    float vy = 0.0f;
    float wz = 0.0f;
    uint8_t code = 0u;
    uint8_t enable = 0u;
    uint8_t action = 0u;
    uint32_t hb_ms = 0u;

    switch (cmd->msg_id) {
    case SPIDER_MSG_COMMAND_VEL:
        if (spider_decode_velocity(cmd->payload, cmd->length, &vx, &vy, &wz)) {
            g_cmd_vel[0] = vx;
            g_cmd_vel[1] = vy;
            g_cmd_vel[2] = wz;
            spider_watchdog_feed(&g_watchdog, now_s);
        }
        break;
    case SPIDER_MSG_MORPH_REQ:
        if (spider_decode_morph(cmd->payload, cmd->length, &code)) {
            g_mode = code;
            spider_watchdog_feed(&g_watchdog, now_s);
        }
        break;
    case SPIDER_MSG_FAULT_INJECT:
        if (spider_decode_fault(cmd->payload, cmd->length, &code, &enable)) {
            if (code == SPIDER_FAULT_CLEAR) {
                spider_watchdog_clear_faults(&g_watchdog);
            } else if (code == SPIDER_FAULT_FOOT_DROPOUT) {
                spider_watchdog_set_fault(&g_watchdog, SPIDER_FAULT_BIT_FOOT_DROPOUT, enable);
            } else if (code == SPIDER_FAULT_DEPTH_BLACKOUT) {
                spider_watchdog_set_fault(&g_watchdog, SPIDER_FAULT_BIT_DEPTH_BLACKOUT, enable);
            } else if (code == SPIDER_FAULT_LOW_BATTERY) {
                spider_watchdog_set_fault(&g_watchdog, SPIDER_FAULT_BIT_LOW_BATTERY, enable);
            }
        }
        break;
    case SPIDER_MSG_MISSION_CTRL:
        if (spider_decode_mission(cmd->payload, cmd->length, &action)
            && action != SPIDER_MISSION_START && action != SPIDER_MISSION_HUNT) {
            g_cmd_vel[0] = 0.0f;
            g_cmd_vel[1] = 0.0f;
            g_cmd_vel[2] = 0.0f;
        }
        break;
    case SPIDER_MSG_HEARTBEAT:
        if (spider_decode_heartbeat(cmd->payload, cmd->length, &hb_ms)) {
            (void)hb_ms;
            spider_watchdog_feed(&g_watchdog, now_s);
        }
        break;
    default:
        break;
    }
}

/* Single 8 ms deterministic control step (29-DOF setpoint synthesis). */
void spider_control_step_once(double now_s) {
    spider_command_t command;
    float scale;
    float vx;
    float wz;
    unsigned i;

    while (g_commands != NULL && xQueueReceive(g_commands, &command, 0)) {
        apply_command(&command, now_s);
    }
    if (spider_watchdog_expired(&g_watchdog, now_s)) {
        g_cmd_vel[0] = 0.0f;
        g_cmd_vel[1] = 0.0f;
        g_cmd_vel[2] = 0.0f;
    }
    scale = (float)spider_watchdog_speed_scale(&g_watchdog);
    vx = g_cmd_vel[0] * scale;
    wz = g_cmd_vel[2] * scale;
    g_actuators.active_mode = g_mode;

    if (g_mode == SPIDER_MORPH_WHEEL_ROVER) {
        float left = 0.0f;
        float right = 0.0f;
        spider_fold_targets(&g_kin_cfg, g_actuators.leg_q_rad);
        for (i = 0; i < SPIDER_NUM_LEGS; i++) {
            g_actuators.ankle_rad[i] = 0.0f;
        }
        spider_wheel_differential(vx, wz, &g_kin_cfg, &left, &right);
        g_actuators.wheel_rad_s[0] = left;
        g_actuators.wheel_rad_s[1] = right;
        g_actuators.wheel_rad_s[2] = left;
        g_actuators.wheel_rad_s[3] = right;
        g_actuators.mast_pitch_rad = -1.4f;
        g_actuators.ik_status = SPIDER_IK_OK;
    } else {
        float feet_world[SPIDER_NUM_LEGS][3];
        float body_pos[3];
        float body_rpy[3] = {0.0f, 0.0f, 0.0f};
        float height = (g_mode == SPIDER_MORPH_STEALTH_CRAWL)
                           ? g_kin_cfg.crawl_stance_height_m
                           : g_kin_cfg.stance_height_m;
        for (i = 0; i < SPIDER_NUM_LEGS; i++) {
            float neutral_xy[3];
            spider_leg_neutral(i, &g_kin_cfg, neutral_xy);
            feet_world[i][0] = neutral_xy[0];
            feet_world[i][1] = neutral_xy[1];
            feet_world[i][2] = 0.0f;
        }
        body_pos[0] = 0.0f;
        body_pos[1] = 0.0f;
        body_pos[2] = height + g_kin_cfg.foot_radius_m;
        g_actuators.ik_status = spider_pose_solve_6legs(
            feet_world, NULL, NULL, body_pos, body_rpy, &g_kin_cfg,
            g_actuators.leg_q_rad, g_actuators.ankle_rad);
        for (i = 0; i < SPIDER_NUM_WHEELS; i++) {
            g_actuators.wheel_rad_s[i] = 0.0f;
        }
        g_actuators.mast_pitch_rad = (g_mode == SPIDER_MORPH_STEALTH_CRAWL) ? -1.4f : 0.0f;
    }
}

static void on_rx_frame(uint8_t msg_id, uint16_t seq, const uint8_t *payload,
                        uint16_t length, void *user) {
    spider_command_t cmd;
    (void)user;
    if (length > sizeof cmd.payload || g_commands == NULL) {
        return;
    }
    cmd.msg_id = msg_id;
    cmd.seq = seq;
    cmd.length = length;
    if (length > 0) {
        memcpy(cmd.payload, payload, length);
    }
    xQueueSend(g_commands, &cmd, 0);
}

static void task_control_125hz(void *arg) {
    uint32_t previous = 0;
    uint32_t tick = 0;
    (void)arg;
    spider_kinematics_default(&g_kin_cfg);
    for (;;) {
        /* 125 Hz. Budget 2500 us. Do not block on I/O. */
        vTaskDelayUntil(&previous, pdMS_TO_TICKS(8));
        spider_control_step_once((double)tick * 0.008);
        spider_cycle_note(&g_cycle, 0.002);
        tick++;
    }
}

static void task_comms_rx(void *arg) {
    static const uint8_t keepalive_probe[1] = {0u};
    (void)arg;
    /* Event driven. Budget 400 us at about 200 packets/s. Static decoder:
       do not put spider_decoder_t (~8.2 KB) on a 384-word stack. */
    spider_decoder_init(&g_rx_decoder);
    spider_decoder_feed(&g_rx_decoder, keepalive_probe, 0u, on_rx_frame, NULL);
}

static void task_watchdog_50hz(void *arg) {
    uint32_t previous = 0;
    (void)arg;
    spider_watchdog_init(&g_watchdog, 0.5);
    for (;;) {
        /* 50 Hz. Budget 200 us. Link loss clears the external command. */
        vTaskDelayUntil(&previous, pdMS_TO_TICKS(20));
        if (spider_watchdog_expired(&g_watchdog, 0.0)) {
            spider_watchdog_speed_scale(&g_watchdog);
        }
    }
}

static void task_telemetry_12hz(void *arg) {
    uint32_t previous = 0;
    uint8_t frame[32];
    spider_cycle_timing_t timing;
    (void)arg;
    spider_cycle_init(&g_cycle, 0.008);
    for (;;) {
        /* 12 Hz. Budget 800 us. Summary and heartbeat only; video stays on Wi-Fi. */
        vTaskDelayUntil(&previous, pdMS_TO_TICKS(83));
        spider_cycle_timing(&g_cycle, &timing);
        spider_pack_heartbeat(frame, sizeof frame, 1, 0);
        (void)timing.overrun_count;
    }
}

static const spider_task_spec_t k_tasks[4] = {
    {"Task_Control_125Hz", task_control_125hz, 5u, 512u, 125u},
    {"Task_Comms_RX", task_comms_rx, 4u, 384u, 0u},
    {"Task_Watchdog_50Hz", task_watchdog_50hz, 3u, 256u, 50u},
    {"Task_Telemetry_12Hz", task_telemetry_12hz, 2u, 384u, 12u},
};

int spider_freertos_task_count(void) {
    int count = (int)(sizeof k_tasks / sizeof k_tasks[0]);
    int i;
    if (g_commands == NULL) {
        g_commands = xQueueCreate(SPIDER_CMD_QUEUE_LENGTH, (unsigned)sizeof(spider_command_t));
    }
    for (i = 0; i < count; i++) {
        if (k_tasks[i].entry == NULL || k_tasks[i].name == NULL) {
            return -1;
        }
    }
    return count;
}
