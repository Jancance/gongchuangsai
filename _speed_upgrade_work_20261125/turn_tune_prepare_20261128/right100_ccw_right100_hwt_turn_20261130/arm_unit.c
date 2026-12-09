#include "chassis_auto_test.h"
#include "heading_controller.h"
#include "heading_source.h"
#include "fusion_motion.h"
#include "fusion_reference.h"
#include <float.h>
#include <math.h>

#define ZONE2_RUN_ID 1U
#define ZONE2_DEG_TO_RAD 0.01745329251994329577f
#define ZONE2_WAIT_READY_MS 15000U
enum { ZONE2_PREPARE, ZONE2_ZERO, ZONE2_TRACK, ZONE2_SECTION_ZERO, ZONE2_STOP, ZONE2_DONE };
enum { ZONE2_FAULT_BACKEND=1U, ZONE2_FAULT_SOURCE, ZONE2_FAULT_REFERENCE, ZONE2_FAULT_HEALTH, ZONE2_FAULT_DEADLINE };
static uint32_t g_zone2_phase, s_generation, s_session, s_power_epoch, s_begin_ms, s_primed;
static uint32_t fault, stop, disarm, begins, zeros;
static HeadingHoldController s_zone2_heading_controller;
static ChassisMotorCommand last[4];
static void fail(uint32_t reason) { fault=reason; }
static uint32_t submit_zero(const ChassisZone2CanStatus *can) { (void)can; zeros++; return 1U; }
static uint32_t quiet_since(const FusionObservation *p,const AppHeadingSource *h,uint32_t t)
{ return p->sample_ms>t && h->rate_ms>t; }
static void RadarZoneSwitch_Unlock(void) {}
uint32_t ChassisAuto_ReadStatus(ChassisAutoStatus *s) { s->active=0U; s->session=7U; return 1U; }
uint32_t ChassisAuto_Zone2Begin(uint32_t run,uint32_t session) { begins++; return run==1U && session==7U; }
void ChassisAuto_Zone2Read(ChassisZone2CanStatus *s) { s->session=8U; s->power_epoch=4U; }
uint32_t ChassisAuto_Zone2Disarm(void) { disarm++; return 1U; }
uint32_t ChassisAuto_RequestStop(void) { stop++; return 1U; }
uint32_t ChassisAuto_Zone2SubmitAt(uint32_t run,uint32_t session,uint32_t generation,uint32_t ms,
    const ChassisMotorCommand command[4])
{
    uint32_t i;
    (void)generation; (void)ms;
    for (i=0;i<4;i++) last[i]=command[i];
    return run==1U && session==8U;
}

#include "right_turn_right_trial.inc"
volatile uint32_t checks,failures,first_failure;
#define CHECK(x) do { ++checks; if (!(x)) { ++failures; if (!first_failure) first_failure=__LINE__; } } while (0)
static void batch(ChassisZone2CanStatus *can,FusionObservation *pose,AppHeadingSource *heading,uint32_t now)
{
    can->ack_generation=s_generation ? s_generation : 1U;
    can->next_batch_ms=now+20U;
    pose->now_ms=pose->sample_ms=heading->rate_ms=now;
    link_step(can,pose,heading,1U,now);
    CHECK(fault==0U);
}
void test_entry(void)
{
    FusionObservation pose={0};
    AppHeadingSource heading={0};
    ChassisZone2CanStatus can={0};
    uint32_t stamp=0U,high=0U,peaks=0U;
    ChassisMotorCommand commands[4];

    CHECK(link_peak(246,245,280,1,&stamp,&high,&peaks)==0U);
    CHECK(link_peak(246,245,280,1,&stamp,&high,&peaks)==0U);
    CHECK(link_peak(240,245,280,2,&stamp,&high,&peaks)==0U);
    CHECK(link_peak(246,245,280,3,&stamp,&high,&peaks)==0U);
    CHECK(link_peak(250,245,280,4,&stamp,&high,&peaks)==1U);
    CHECK(link_peak(280,245,280,5,&stamp,&high,&peaks)==1U);
    g_zone2_phase=ZONE2_PREPARE;
    s_begin_ms=100U;
    link_step(&can,&pose,&heading,1U,200U);
    CHECK(g_zone2_phase==ZONE2_ZERO && s_session==8U && s_power_epoch==4U && begins==1U);
    can.session=8U; can.power_epoch=4U; can.ready=1U; can.ack_mask=15U; can.tx_complete_mask=15U;
    pose.position=(FusionPoint){100.0f,200.0f};
    heading.yaw_deg=140.0f;
    batch(&can,&pose,&heading,300U);
    CHECK(zeros==1U && s_link_stage==0U);
    can.zero_confirmed=1U; can.zero_ack_ms=310U;
    batch(&can,&pose,&heading,380U);
    CHECK(s_link_stage==LINK_RIGHT1 && s_link_corner.x_mm==100.0f && s_link_corner.y_mm==-800.0f);
    CHECK(s_link_goal.x_mm==1100.0f && s_link_goal.y_mm==-800.0f && s_link_yaw1==90.0f && s_link_hwt_yaw1==-130.0f);
    can.zero_confirmed=0U;
    pose.position=(FusionPoint){97.0f,204.0f};
    CHECK(link_commands(&can,&pose,0.0f,commands)==1U);
    CHECK(g_right_turn_right.correction_x_mm_s==6.0f && g_right_turn_right.correction_y_mm_s==-8.0f);
    pose.position=s_link_corner;
    batch(&can,&pose,&heading,3100U);
    CHECK(s_link_stage==LINK_TURN && g_right_turn_right.turn_rpm==204.0f);
    /* HWT says 75 degrees into the turn while the map is still at 55. */
    pose.heading_deg=55.0f; heading.yaw_deg=-145.0f; heading.rate_dps=35.0f;
    batch(&can,&pose,&heading,3180U);
    CHECK(s_link_stage==LINK_OVERLAP && g_right_turn_right.turn_rpm==34.0f && g_right_turn_right.second_ms==3200U);
    CHECK(g_right_turn_right.error_yaw_deg==15.0f && pose.heading_deg==55.0f);
    batch(&can,&pose,&heading,3260U);
    CHECK(last[0].speed_raw!=last[1].speed_raw || last[0].speed_raw!=last[2].speed_raw);
    pose.heading_deg=90.4f; heading.yaw_deg=-129.6f; heading.rate_dps=0.5f;
    batch(&can,&pose,&heading,3340U);
    batch(&can,&pose,&heading,3420U);
    batch(&can,&pose,&heading,3500U);
    batch(&can,&pose,&heading,3580U);
    batch(&can,&pose,&heading,3660U);
    CHECK(s_link_stage==LINK_RIGHT2 && g_right_turn_right.turn_settled_ms>g_right_turn_right.second_ms);
    pose.position=s_link_goal; pose.heading_deg=90.0f; heading.yaw_deg=-130.0f; heading.rate_dps=0.0f;
    s_zone2_heading_controller=(HeadingHoldController){0};
    batch(&can,&pose,&heading,6000U);
    CHECK(s_link_stage==LINK_ZERO && g_zone2_phase==ZONE2_SECTION_ZERO);
    can.zero_confirmed=1U; can.zero_ack_ms=6001U;
    batch(&can,&pose,&heading,6080U);
    CHECK(g_zone2_phase==ZONE2_STOP && stop==1U);
    can.state=CHASSIS_AUTO_DONE; can.result=1U; can.wheel_quiet=1U; can.stop_ack_ms=6090U;
    batch(&can,&pose,&heading,6160U);
    CHECK(g_zone2_phase==ZONE2_DONE && disarm==1U && g_right_turn_right.stop_mask==15U && !s_primed);
}
