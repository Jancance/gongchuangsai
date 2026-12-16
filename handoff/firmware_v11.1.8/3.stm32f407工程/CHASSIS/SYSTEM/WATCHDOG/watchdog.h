#ifndef WATCHDOG_H
#define WATCHDOG_H

#include <stdint.h>

extern volatile uint32_t g_watchdog_started;
extern volatile uint32_t g_watchdog_feed_count;
extern volatile uint32_t g_reset_iwdg;
extern volatile uint32_t g_reset_flags;

enum {
    WATCHDOG_WHEEL_VERIFY_COMMAND = 1U,
    WATCHDOG_WHEEL_VERIFY_STATUS,
    WATCHDOG_WHEEL_VERIFY_ZERO_SPEED
};


#if APP_ZONE2_MISSION_ENABLE && !APP_ZONE2_CHASSIS_ONLY && !APP_MOTOR_OFFLINE_ONLY
typedef struct {
    uint32_t tick,feed_count,seen_mask,heartbeat_tick[3],bad_heartbeat;
    uint32_t safety_fault,safety_ready,rtos_fault,can_fault,can_test,vm;
    uint32_t chassis_state,chassis_cause,stop_mask;
    uint32_t zone_phase,completed_legs,section,trim_phase,station_body;
    uint32_t first_nav_fault,first_nav_tick,first_path_error,station_ticket,station_kind;
    uint32_t source_state,source_prep,source_item,arm_state,arm_request,low_phase;
    uint32_t region[18];
} WatchdogStationSample;

typedef struct {
    uint32_t magic,sequence;
    WatchdogStationSample sample;
    uint32_t checksum;
} WatchdogStationRecord;

typedef struct {
    uint32_t reset_flags;
    WatchdogStationRecord before_reset,first_fault;
} WatchdogStationResetEvidence;

#define WATCHDOG_NAV_HEALTH_WORDS 32U
typedef struct {
    uint32_t tick_ms, session, state, check, address, io_result;
    uint32_t status_mask, speed_mask, status[4];
    float rpm[4];
} WatchdogWheelVerify;

extern volatile WatchdogWheelVerify g_watchdog_wheel_verify_before_reset;
void Watchdog_RecordWheelVerify(const WatchdogWheelVerify *sample);
extern volatile WatchdogStationResetEvidence g_watchdog_station_reset;
extern volatile uint32_t g_watchdog_nav_health_before_reset[WATCHDOG_NAV_HEALTH_WORDS];
void Watchdog_RecordNavHealth(const volatile uint32_t values[WATCHDOG_NAV_HEALTH_WORDS]);
void Watchdog_RecordStation(const WatchdogStationSample *sample);
#endif

uint32_t Watchdog_Init(void);
void Watchdog_Feed(void);

#endif
