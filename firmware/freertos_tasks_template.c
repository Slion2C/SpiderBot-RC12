/* FreeRTOS task map for the 8 ms morph controller.
   Host review build (no RTOS headers):
     gcc -std=c99 -O2 -Wall -Wextra -Werror -c freertos_tasks_template.c
   A board build defines SPIDER_FREERTOS_AVAILABLE and supplies FreeRTOS.h.
   Rates below are allocations, not measured WCET. */

#include "spider_protocol.h"
#include "spider_watchdog.h"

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

typedef struct spider_task_spec {
    const char *name;
    void (*entry)(void *arg);
    unsigned priority;
    unsigned stack_words;
    unsigned period_hz;
} spider_task_spec_t;

static spider_watchdog_t g_watchdog;
static spider_cycle_monitor_t g_cycle;
static QueueHandle_t g_commands;

static void task_control_125hz(void *arg) {
    uint32_t previous = 0;
    spider_command_t command;
    (void)arg;
    for (;;) {
        /* 125 Hz. Budget 2500 us. Do not block on I/O. */
        vTaskDelayUntil(&previous, pdMS_TO_TICKS(8));
        while (xQueueReceive(g_commands, &command, 0)) {
            (void)command.msg_id;
        }
        spider_cycle_note(&g_cycle, 0.002);
    }
}

static void task_comms_rx(void *arg) {
    spider_decoder_t *decoder;
    spider_command_t command;
    (void)arg;
    /* Event driven. Budget 400 us at about 200 packets/s. Static decoder:
       do not put spider_decoder_t on a 384-word stack. */
    decoder = (spider_decoder_t *)0;
    (void)decoder;
    command.msg_id = SPIDER_MSG_HEARTBEAT;
    command.seq = 0;
    command.length = 0;
    xQueueSend(g_commands, &command, 0);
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
