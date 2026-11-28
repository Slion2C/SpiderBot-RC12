#include "spider_watchdog.h"

#include <string.h>

void spider_watchdog_init(spider_watchdog_t *wd, double timeout_s) {
    memset(wd, 0, sizeof *wd);
    wd->timeout_s = timeout_s > 0.0 ? timeout_s : 0.5;
    wd->soc = 1.0;
}

void spider_watchdog_feed(spider_watchdog_t *wd, double now_s) {
    wd->armed = 1;
    wd->last_feed_s = now_s;
}

int spider_watchdog_expired(const spider_watchdog_t *wd, double now_s) {
    if (!wd->armed) {
        return 0;
    }
    return (now_s - wd->last_feed_s) > wd->timeout_s;
}

void spider_watchdog_set_fault(spider_watchdog_t *wd, uint32_t bit, int enable) {
    if (enable) {
        wd->faults |= bit;
    } else {
        wd->faults &= ~bit;
    }
}

void spider_watchdog_clear_faults(spider_watchdog_t *wd) {
    wd->faults = 0;
}

void spider_watchdog_set_soc(spider_watchdog_t *wd, double soc) {
    if (soc < 0.0) {
        soc = 0.0;
    } else if (soc > 1.0) {
        soc = 1.0;
    }
    wd->soc = soc;
}

void spider_watchdog_set_thermal(spider_watchdog_t *wd, int alarm, int limit) {
    wd->temp_alarm = alarm ? 1 : 0;
    wd->temp_limit = limit ? 1 : 0;
}

double spider_watchdog_speed_scale(const spider_watchdog_t *wd) {
    double scale = (wd->soc < 0.08 || (wd->faults & SPIDER_FAULT_BIT_LOW_BATTERY)) ? 0.25 : 1.0;
    if (wd->temp_limit) {
        if (scale > 0.4) {
            scale = 0.4;
        }
    } else if (wd->temp_alarm) {
        if (scale > 0.7) {
            scale = 0.7;
        }
    }
    return scale;
}

void spider_cycle_init(spider_cycle_monitor_t *mon, double nominal_s) {
    memset(mon, 0, sizeof *mon);
    mon->nominal_s = nominal_s > 0.0 ? nominal_s : 0.008;
}

void spider_cycle_note(spider_cycle_monitor_t *mon, double elapsed_s) {
    double elapsed = elapsed_s < 0.0 ? 0.0 : elapsed_s;
    mon->samples[mon->head] = elapsed;
    mon->head++;
    if (mon->head >= SPIDER_CYCLE_SAMPLES) {
        mon->head = 0;
    }
    if (mon->count < SPIDER_CYCLE_SAMPLES) {
        mon->count++;
    }
    if (elapsed > mon->nominal_s * 1.25) {
        mon->overrun_count++;
    }
}

void spider_cycle_timing(const spider_cycle_monitor_t *mon, spider_cycle_timing_t *out) {
    unsigned i;
    double sum = 0.0;
    double peak = 0.0;
    double jitter = 0.0;
    if (out == NULL) {
        return;
    }
    out->avg_ms = 0.0;
    out->max_ms = 0.0;
    out->jitter_ms = 0.0;
    out->overrun_count = mon->overrun_count;
    if (mon->count == 0) {
        return;
    }
    for (i = 0; i < mon->count; i++) {
        double sample = mon->samples[i];
        double delta = sample - mon->nominal_s;
        if (delta < 0.0) {
            delta = -delta;
        }
        sum += sample;
        if (sample > peak) {
            peak = sample;
        }
        if (delta > jitter) {
            jitter = delta;
        }
    }
    out->avg_ms = (sum / (double)mon->count) * 1000.0;
    out->max_ms = peak * 1000.0;
    out->jitter_ms = jitter * 1000.0;
}
