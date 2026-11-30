#ifndef WATCHDOG_H
#define WATCHDOG_H

#include <stdint.h>

extern volatile uint32_t g_watchdog_started;
extern volatile uint32_t g_watchdog_feed_count;
extern volatile uint32_t g_reset_iwdg;
extern volatile uint32_t g_reset_flags;

typedef struct {
    uint32_t checkpoint, tick, seen_mask, heartbeat_tick[3], bad_heartbeat;
    uint32_t safety_fault, safety_ready, rtos_fault, can_test, can_fault, can_task_count;
    uint32_t vm_request, chassis_state, chassis_cause, zone2_phase, link_stage, zone2_fault;
    uint32_t feed_count;
} WatchdogDiagnosticSample;

typedef struct {
    uint32_t magic, sequence;
    WatchdogDiagnosticSample sample;
    uint32_t checksum;
} WatchdogDiagnosticRecord;

typedef struct {
    uint32_t reset_flags;
    WatchdogDiagnosticRecord before_reset, first_iwdg;
} WatchdogResetEvidence;

extern volatile WatchdogResetEvidence g_watchdog_reset_evidence;
void Watchdog_Record(const WatchdogDiagnosticSample *sample);
uint32_t Watchdog_Init(void);
void Watchdog_Feed(void);

#endif
