#ifndef LIFT_RULER_ADAPTER_H
#define LIFT_RULER_ADAPTER_H
#define LIFT_RULER_SERVICE_ENABLED (VEHICLE_LIFT_RULER_ONLY || VEHICLE_INTEGRATED_ENABLE)
#include <stdint.h>
#include "lift_ruler_calibration.h"
extern LiftRulerController g_lift_ruler_controller;
extern volatile uint32_t g_lift_ruler_request,g_lift_ruler_rejected;
extern volatile uint32_t g_lift_ruler_state,g_lift_ruler_phase,g_lift_ruler_cause,g_lift_ruler_samples;
extern volatile uint32_t g_lift_ruler_options,g_lift_ruler_encoder_before,g_lift_ruler_encoder_after;
extern volatile uint32_t g_lift_ruler_stop_pending,g_lift_ruler_stop_unconfirmed,g_lift_ruler_vm_request;
extern volatile int32_t g_lift_ruler_before_raw,g_lift_ruler_after_raw,g_lift_ruler_target_raw;
uint32_t LiftRuler_StartupPrepare(void);
void LiftRuler_DebugKey(void);
void LiftRuler_DebugService(void);
void LiftRuler_DebugSafety(void);
uint32_t LiftRuler_DebugCanAllowed(uint8_t,const uint8_t*,uint32_t);
extern volatile uint32_t g_lift_compare_operation,g_lift_compare_top_valid,g_lift_compare_home_flags;
extern volatile uint32_t g_lift_compare_home_seen,g_lift_compare_home_reported,g_lift_compare_home_exit;
extern volatile uint32_t g_lift_compare_speed_raw,g_lift_compare_move_elapsed_ms;
extern volatile int32_t g_lift_compare_top_raw;
extern volatile uint32_t g_lift_compare_target_pulses;
uint32_t LiftRuler_ReadHomeParameters(uint8_t out[17]);
#endif
