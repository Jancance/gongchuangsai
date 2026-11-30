#include "chassis_odometry.h"
#include "fusion_motion.h"
#include "zone2_motion_reference.h"
#include <math.h>
#include <string.h>

#define RAD 0.01745329251994329577f
#define CHECK(id,cond) do { ++checks; if (!(cond)) { ++failures; if (!first_failure) first_failure=(id); } } while (0)
volatile uint32_t checks, failures, first_failure;
volatile float reverse_rpm[4];
volatile float headroom_rpm[2][4];
static FusionInput path;
static FusionPlan plan;
static Zone2NavRoute route;
static Zone2MotionReference reference;

static void test_feedback(void)
{
    const float yaw_sign[4]={-1,1,-1,1};
    const float lateral_sign[4]={1,-1,-1,1};
    const float mm_per_rpm=77.0f*3.14159265359f/60.0f;
    FusionMotionFeedbackInput input={0};
    FusionMotionFeedbackBatch batch={0};
    uint32_t i;
    float rate=FusionMotion_TurnYawRate(90.0f*RAD,0.0f);
    CHECK(101,fabsf(rate-218.7f*RAD)<0.0001f);
    CHECK(102,fabsf(FusionMotion_TurnYawRate(-179.0f*RAD,179.0f)-4.86f*RAD)<0.0001f);
    CHECK(103,fabsf(FusionMotion_TurnYawRate(179.0f*RAD,-179.0f)+4.86f*RAD)<0.0001f);
    input.direct_yaw_enabled=1U;
    input.direct_yaw_rad_s=rate;
    input.direct_measured_yaw_rad=0.0f;
    input.heading_pd_enabled=1U;
    input.heading_correction_rpm=11.0f;
    input.committed.yaw=1.0f*RAD;
    for(i=0;i<4U;i++) input.slot_yaw_delta[i]=0.01f;
    CHECK(104,FusionMotion_FeedbackBatch(&input,&batch));
    for(i=0;i<4U;i++) {
        CHECK(105+i,fabsf(batch.wheels.rpm[i]-yaw_sign[i]*209.0f*rate/mm_per_rpm)<0.501f);
        CHECK(109+i,batch.commands[i].address==i+1U && batch.commands[i].direction==1U);
    }
    CHECK(113,batch.correction.yaw==0.0f);

    input.reference.x=40.0f;
    input.reference.y=30.0f;
    input.direct_yaw_rad_s=-rate;
    CHECK(114,FusionMotion_FeedbackBatch(&input,&batch));
    CHECK(115,fabsf(batch.correction.x-24.0f)<1e-5f && fabsf(batch.correction.y-18.0f)<1e-5f);
    for(i=0;i<4U;i++) {
        const float ideal=(24.0f+lateral_sign[i]*18.0f-yaw_sign[i]*209.0f*rate)/mm_per_rpm;
        reverse_rpm[i]=batch.wheels.rpm[i];
        CHECK(123+i,fabsf(reverse_rpm[i]-ideal)<0.501f);
    }
    input.reference.x=3.0f;
    input.reference.y=-4.0f;
    CHECK(117,FusionMotion_FeedbackBatch(&input,&batch));
    CHECK(118,batch.correction.x==6.0f && batch.correction.y==-8.0f);

    memset(&input,0,sizeof(input));
    input.heading_pd_enabled=1U;
    input.heading_correction_rpm=4.0f;
    CHECK(119,FusionMotion_FeedbackBatch(&input,&batch));
    CHECK(120,batch.wheels.rpm[0]==-4.0f && batch.wheels.rpm[1]==4.0f && batch.correction.yaw==0.0f);
    input.reference.yaw=2.0f*RAD;
    input.reference_complete=input.capture_complete=1U;
    CHECK(121,FusionMotion_FeedbackBatch(&input,&batch) && batch.finish_requested);
    input.reference.yaw=2.01f*RAD;
    CHECK(122,FusionMotion_FeedbackBatch(&input,&batch) && !batch.finish_requested);

    memset(&input,0,sizeof(input));
    input.reference.yaw=input.measured.yaw=90.0f*RAD;
    input.reference_complete=input.capture_complete=input.direct_yaw_enabled=1U;
    input.direct_yaw_rad_s=FusionMotion_TurnYawRate(input.reference.yaw,60.0f);
    input.direct_measured_yaw_rad=60.0f*RAD;
    for(i=0;i<4U;i++) input.slot_to[i].x=8.0f;
    CHECK(127,FusionMotion_FeedbackBatch(&input,&batch) && !batch.finish_requested);
    for(i=0;i<4U;i++) {
        const float body_x=50.0f,body_y=-86.60254f; /* World +X, live HWT +60 deg. */
        const float ideal=(body_x+lateral_sign[i]*body_y+yaw_sign[i]*209.0f*input.direct_yaw_rad_s)/mm_per_rpm;
        CHECK(128+i,fabsf(batch.wheels.rpm[i]-ideal)<0.501f);
    }
    input.measured.yaw=45.0f*RAD;
    input.direct_yaw_rad_s=FusionMotion_TurnYawRate(input.reference.yaw,89.0f);
    input.direct_measured_yaw_rad=89.0f*RAD;
    CHECK(132,FusionMotion_FeedbackBatch(&input,&batch) && batch.finish_requested);
    CHECK(133,batch.wheels.rpm[0]==0.0f && batch.wheels.rpm[1]==0.0f &&
        batch.wheels.rpm[2]==0.0f && batch.wheels.rpm[3]==0.0f);

    input.direct_yaw_enabled=0U;
    input.reference_complete=input.capture_complete=0U;
    input.measured.yaw=90.0f*RAD;
    CHECK(134,FusionMotion_FeedbackBatch(&input,&batch));
    for(i=0;i<4U;i++)
        CHECK(135+i,fabsf(batch.wheels.rpm[i]+100.0f*lateral_sign[i]/mm_per_rpm)<.501f);
}

static void test_headroom(void)
{
    const float yaw_sign[4]={-1,1,-1,1};
    const float side_sign[4]={1,-1,-1,1};
    const float vx_offset[4]={0,-30,-60,-10}, vy[4]={0,5,8,4};
    const float mm_per_rpm=77.0f*3.14159265359f/60.0f;
    FusionMotionFeedbackInput input;
    FusionMotionFeedbackBatch batch;
    float base[4],yaw[4];
    uint32_t direction,scenario,i;
    for(direction=0U;direction<2U;direction++) {
        float sign=direction?1.0f:-1.0f;
        for(scenario=0U;scenario<3U;scenario++) {
            const float speeds[]={400.0f,1600.0f,1700.0f};
            float speed=speeds[scenario];
            float ratio=1.0f;
            uint32_t id=400U+direction*50U+scenario*10U;
            memset(&input,0,sizeof(input));
            input.direct_yaw_enabled=1U;
            input.reference.x=100.0f; /* +30 world X after position limit. */
            input.reference.yaw=sign*90.0f*RAD;
            input.direct_measured_yaw_rad=sign*45.0f*RAD;
            input.direct_yaw_rad_s=FusionMotion_TurnYawRate(input.reference.yaw,sign*45.0f);
            for(i=0U;i<4U;i++) {
                float x=speed+vx_offset[i]+30.0f;
                const float c=.70710678f,s=sign*c;
                float candidate;
                input.slot_to[i]=(FusionMotionPoint){(speed+vx_offset[i])*.08f,vy[i]*.08f};
                base[i]=(c*x+s*vy[i]+side_sign[i]*(-s*x+c*vy[i]))/mm_per_rpm;
                yaw[i]=209.0f*yaw_sign[i]*input.direct_yaw_rad_s/mm_per_rpm;
                candidate=(680.0f-copysignf(1.0f,yaw[i])*base[i])/fabsf(yaw[i]);
                if(candidate<ratio)ratio=candidate;
            }
            CHECK(id,scenario==2U ? ratio<1.0f : ratio==1.0f);
            CHECK(id+1,FusionMotion_FeedbackBatch(&input,&batch));
            CHECK(id+2,fabsf(batch.correction.x-30.0f)<1e-5f && batch.correction.y==0.0f);
            for(i=0U;i<4U;i++) {
                if(scenario==2U)headroom_rpm[direction][i]=batch.wheels.rpm[i];
                CHECK(id+3+i,fabsf(batch.wheels.rpm[i]-(base[i]+ratio*yaw[i]))<.501f);
            }
        }
    }
}

static void test_yaw_history(void)
{
    ChassisOdometry odom;
    ChassisOdometry_Init(&odom);
    ChassisOdometry_Yaw(&odom,179.0f,100U);
    ChassisOdometry_Yaw(&odom,-176.36f,120U);
    CHECK(200,odom.rejected && odom.yaw.count==1U);

    ChassisOdometry_Init(&odom);
    ChassisOdometry_YawAtRate(&odom,179.0f,100U,280.0f);
    ChassisOdometry_YawAtRate(&odom,-176.36f,120U,280.0f);
    CHECK(201,!odom.rejected && odom.yaw.count==2U);
    CHECK(202,fabsf(odom.yaw.points[1].value-183.64f)<0.001f);
    ChassisOdometry_YawAtRate(&odom,-169.36f,140U,280.0f);
    CHECK(203,odom.rejected && odom.yaw.count==1U);

    ChassisOdometry_Init(&odom);
    ChassisOdometry_YawAtRate(&odom,-179.0f,100U,280.0f);
    ChassisOdometry_YawAtRate(&odom,176.36f,120U,280.0f);
    CHECK(204,!odom.rejected && odom.yaw.count==2U);
    CHECK(205,fabsf(odom.yaw.points[1].value+183.64f)<0.001f);
    ChassisOdometry_YawAtRate(&odom,169.36f,140U,280.0f);
    CHECK(206,odom.rejected && odom.yaw.count==1U);
}

static void test_planner(void)
{
    FusionCheck check;
    FusionMotionVector at,after;
    float target=0.0f;
    uint32_t elapsed=0U,i;
    path.identity=(FusionIdentity){21,1,1,1,2,0};
    path.model_only=1U;
    path.count=3U;
    path.config=(FusionConfig){.body_length_mm=283,.body_width_mm=254,
        .position_budget_mm=5,.heading_budget_deg=1,.position_tolerance_mm=5,.max_error_mm=5,
        .stop_speed_mm_s=2,.stop_omega_deg_s=1.5f,.start_heading_deg=0,.goal_heading_deg=90,
        .acceleration_hint_mm_s2=2500,.cross_gain_s=1,.lateral_cap_mm_s=40,.preview_s=.05f,
        .wheel_limit_rpm=640,.heading_reserve_rpm=20,.speed_state_margin_mm_s=5,.max_age_ms=200};
    path.config.geometry=g_chassis_geometry;
    path.points[0]=(FusionPoint){720,240};
    path.points[1]=(FusionPoint){240,240};
    path.points[2]=(FusionPoint){240,720};
    path.speed_mm_s[0]=path.speed_mm_s[1]=400.0f;
    route.visited_mask=(1UL<<1)|(1UL<<0)|(1UL<<9);
    route.corner_mask=1UL<<1;
    CHECK(300,FusionReference_Prepare(&plan,&path,&check));
    CHECK(301,Zone2MotionReference_PrepareRoute(&plan,&reference,&route));
    CHECK(302,reference.section_count==1U && reference.span_count==3U);
    for(i=0;i<reference.span_count;i++) {
        if(Zone2MotionReference_TurnTarget(&reference,0,(int32_t)elapsed,&target)==1U) break;
        elapsed+=reference.spans[i].duration_ms;
    }
    CHECK(303,i>0U && i<reference.span_count && fabsf(target-90.0f*RAD)<.0001f);
    CHECK(304,Zone2MotionReference_TurnTarget(&reference,0,(int32_t)elapsed-1,&target)==0U);
    CHECK(305,Zone2MotionReference_Sample(&reference,0,(int32_t)elapsed,&at));
    CHECK(306,Zone2MotionReference_Sample(&reference,0,(int32_t)elapsed+80,&after));
    CHECK(307,hypotf(after.x-at.x,after.y-at.y)>.5f);
    if(i<reference.span_count) elapsed+=reference.spans[i].duration_ms;
    CHECK(308,Zone2MotionReference_TurnTarget(&reference,0,(int32_t)elapsed,&target)==2U);

    route.corner_mask=0U;
    CHECK(309,Zone2MotionReference_PrepareRoute(&plan,&reference,&route));
    CHECK(310,reference.section_count>=2U && Zone2MotionReference_TurnTarget(&reference,0,0,&target)==1U);
    route.corner_mask=1UL<<1;
    path.boxes[0]=(FusionBox){425,425,430,430};
    path.box_count=1U;
    CHECK(311,FusionReference_Prepare(&plan,&path,&check));
    CHECK(312,Zone2MotionReference_PrepareRoute(&plan,&reference,&route));
    CHECK(313,reference.section_count>=2U && Zone2MotionReference_TurnTarget(&reference,0,0,&target)==1U);
}

void test_entry(void)
{
    test_feedback();
    test_headroom();
    test_yaw_history();
    test_planner();
}
