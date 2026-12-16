#ifndef ZONE2_MOTION_REFERENCE_H
#define ZONE2_MOTION_REFERENCE_H

#include "fusion_motion.h"
#include "fusion_reference.h"
#include "zone2_nav_path.h"

enum { SPAN_LINE, SPAN_BLEND, SPAN_TURN, SPAN_S_LINE };

#define ZONE2_ROLLING_EXIT_ERROR_DEG 3.0f
#define ZONE2_ROLLING_EXIT_RATE_DPS 8.0f
#define ZONE2_RADAR_STATIONARY_TURN 3U

#define ZONE2_MOTION_SPAN_COUNT (2U*FUSION_POINTS-1U)
#define ZONE2_MOTION_SECTION_COUNT (FUSION_POINTS+1U)

typedef struct {
    uint32_t duration_ms;
    uint32_t first_span,span_count,terminal;
    float hold_rad; /* Per-section heading, including checked coarse exit prefix. */
    uint32_t rolling_turn_exit; /* Rolling certificate or radar stationary turn marker. */
} Zone2MotionSection;

typedef struct {
    uint32_t duration_ms,kind,ramp_ms;
    union {
        struct { FusionPoint control[6]; float start_rad,delta_rad; } blend;
        struct {
            FusionPoint from,to;
            float entry,cruise,exit;
            float rise_s,fall_s;
            float heading_rad;
            float rise_blend_s,fall_blend_s;
            int32_t straight_direction;
        } line;
        struct { FusionPoint center; float start_rad,delta_rad; } turn;
    } data;
} Zone2MotionSpan;

typedef struct {
    uint32_t section_count,duration_ms,span_count;
    float hold_rad;
    Zone2MotionSection sections[ZONE2_MOTION_SECTION_COUNT];
    Zone2MotionSpan spans[ZONE2_MOTION_SPAN_COUNT];
} Zone2MotionReference;

#if APP_ZONE2_RADAR_NAV_ENABLE && APP_ZONE2_MISSION_ENABLE
/* Add a checked station-departure yaw correction to the prepared route. */
uint32_t Zone2MotionReference_PrepareDeparture(const FusionPlan *plan,Zone2MotionReference *reference,
    FusionPoint position,float live_deg,float aligned_deg);
#endif

/* Use distinct objects. The caller supplies a valid immutable FusionPlan and
 * static reference storage. On failure section_count is zero. The modeled
 * time includes 160 ms at interior translation stops; real stops are separate. */
uint32_t Zone2MotionReference_Prepare(const FusionPlan *plan,Zone2MotionReference *reference);
uint32_t Zone2MotionReference_PrepareRoute(FusionPlan *plan,Zone2MotionReference *reference,
    Zone2NavRoute *route);
enum {
    ZONE2_ASTAR_SWEEP_LINE=1U, ZONE2_ASTAR_SWEEP_TURN=2U,
    ZONE2_ASTAR_SWEEP_YAW_TAIL=4U, ZONE2_ASTAR_SWEEP_ENTRY=8U
};
/* Last successful A* reference prepared with a sweep rejection. */
extern volatile uint32_t g_zone2_astar_sweep_fallback_run_id;
extern volatile uint32_t g_zone2_astar_sweep_fallback_path_id;
extern volatile uint32_t g_zone2_astar_sweep_fallback_mask;
/* Explicit configured raw-parking return only (node 1, route path 3 or 6).
 * Uses the ordinary real section-end stop/quiet handshake, with no fixed dwell. */
uint32_t Zone2MotionReference_PrepareWithStop(const FusionPlan *plan,
    Zone2MotionReference *reference,uint32_t stop_node);
/* Time is relative to the selected section, clamped at both ends. The
 * caller waits for real stop evidence before selecting the next section. */
/* Finds the certified turn overlapping this batch or its completed turn in the
 * same section. Returns 1 while in the turn and 2 on its certified trailing line. */
uint32_t Zone2MotionReference_CanRollFromTurn(const Zone2MotionReference *reference,
    uint32_t section,FusionPoint position,float live_deg,float odom_deg,float rate_dps);
uint32_t Zone2MotionReference_TurnTarget(const Zone2MotionReference *reference,
    uint32_t section,int32_t batch_ms,float *target_rad);
/* Previous is the current target until a second moving turn begins in this section. */
uint32_t Zone2MotionReference_TurnTargets(const Zone2MotionReference *reference,
    uint32_t section,int32_t batch_ms,float *target_rad,float *previous_rad);
/* Signed body axis of one tuned straight: +1 forward, -1 reverse, +2 left, -2 right. */
int32_t Zone2MotionReference_StraightDirection(const Zone2MotionReference *reference,
    uint32_t section,int32_t from_ms,int32_t through_ms);
uint32_t Zone2MotionReference_Sample(const Zone2MotionReference *reference,
    uint32_t section,int32_t elapsed_ms,FusionMotionVector *pose);

#endif
