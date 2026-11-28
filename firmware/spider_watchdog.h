#ifndef SPIDER_WATCHDOG_H
#define SPIDER_WATCHDOG_H

/* Link timeout, fault bits, and the speed scale from lib/embedded_runtime.py.
   The joule and thermal integrators stay on the Python host. This module
   only applies the same scale once SOC and the thermal flags are known. */

#include <stdint.h>

#define SPIDER_FAULT_BIT_FOOT_DROPOUT (1u << 0)
#define SPIDER_FAULT_BIT_DEPTH_BLACKOUT (1u << 1)
#define SPIDER_FAULT_BIT_LOW_BATTERY (1u << 2)

#define SPIDER_CYCLE_SAMPLES 250

typedef struct spider_watchdog {
    double timeout_s;
    int armed;
    double last_feed_s;
    uint32_t faults;
    int temp_alarm;
    int temp_limit;
    double soc;
} spider_watchdog_t;

typedef struct spider_cycle_monitor {
    double nominal_s;
    double samples[SPIDER_CYCLE_SAMPLES];
    unsigned count;
    unsigned head;
    uint32_t overrun_count;
} spider_cycle_monitor_t;

typedef struct spider_cycle_timing {
    double avg_ms;
    double max_ms;
    double jitter_ms;
    uint32_t overrun_count;
} spider_cycle_timing_t;

void spider_watchdog_init(spider_watchdog_t *wd, double timeout_s);
void spider_watchdog_feed(spider_watchdog_t *wd, double now_s);
int spider_watchdog_expired(const spider_watchdog_t *wd, double now_s);
void spider_watchdog_set_fault(spider_watchdog_t *wd, uint32_t bit, int enable);
void spider_watchdog_clear_faults(spider_watchdog_t *wd);
void spider_watchdog_set_soc(spider_watchdog_t *wd, double soc);
void spider_watchdog_set_thermal(spider_watchdog_t *wd, int alarm, int limit);
double spider_watchdog_speed_scale(const spider_watchdog_t *wd);

void spider_cycle_init(spider_cycle_monitor_t *mon, double nominal_s);
void spider_cycle_note(spider_cycle_monitor_t *mon, double elapsed_s);
void spider_cycle_timing(const spider_cycle_monitor_t *mon, spider_cycle_timing_t *out);

#endif
