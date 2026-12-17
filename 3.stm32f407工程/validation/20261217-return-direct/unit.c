#include "zone2_motion_reference.h"
#include "zone2_nav_schedule.h"
#include "field_map.h"
volatile uint32_t unexpected_calls;
void RadarObserver_Cancel(void) {unexpected_calls++;}
bool RadarObserver_GetMap(uint32_t run,RadarObserverMap *map){unexpected_calls++;return false;}
void RadarObserver_GetStatus(RadarObserverStatus *status){unexpected_calls++;}
int V9_Path(uint8_t a,uint8_t b,radar_client_path_result_t *out){unexpected_calls++;return 0;}

#include "radar_zone_config.h"
#include <math.h>
#include <string.h>

volatile uint32_t checks, failures, first_failure, failed_mask[3],failure_lines[128],diag[32],di;
#define CHECK(expression) do { checks++; if (!(expression)) { if(failures<128)failure_lines[failures]=__LINE__; failures++; if (!first_failure) first_failure=__LINE__; } } while (0)

volatile float qr_metrics[4][4],qr_pass_metrics[4][10];
volatile uint32_t sweep_masks[4];
volatile float resume_metrics[4][5],resume_stops[4][12];
static const float rad = .01745329251994329577f;
static Zone2NavMap map;
volatile uint32_t v9_committed,v9_revision=17,v9_locked=1;
uint32_t V9_MapReady(uint32_t zone){return zone==1 || zone==2;}
static Zone2NavGeometry geometry;
static Zone2NavLeg leg;
static radar_client_path_result_t reply;
static Zone2NavRoute route;
static FusionPlan plan;
static Zone2MotionReference reference;

static uint32_t waypoint(uint8_t id,FusionPoint *point)
{
    if(!Zone2NavPath_GridCenter(id,point))return 0;
    if(point->x_mm==240)point->x_mm=350;
    if(point->y_mm==2160)point->y_mm=2050;
    return 1;
}

static uint32_t fixture(const uint8_t *ids,uint32_t count,float start,float goal)
{
    map=(Zone2NavMap){.context={21,17,2,5,4,2,RADAR_COMPETITION_NODE_ID,2},.occupied_mask=0x1ffffff,.valid=1};
    geometry=(Zone2NavGeometry){.config={
        .start_heading_deg=start, .goal_heading_deg=goal, .position_budget_mm=5, .heading_budget_deg=1,
        .position_tolerance_mm=5, .max_error_mm=5, .stop_speed_mm_s=2, .stop_omega_deg_s=1.5,
        .acceleration_hint_mm_s2=2500, .cross_gain_s=1, .lateral_cap_mm_s=40, .preview_s=.05f,
        .wheel_limit_rpm=640, .heading_reserve_rpm=20, .speed_state_margin_mm_s=5, .max_age_ms=200},
        .speed_mm_s=2000};
    leg=(Zone2NavLeg){ids[0],ids[count-1],start,goal};
    if(!waypoint(leg.start,&geometry.actual) ||
       !waypoint(leg.goal,&geometry.terminal)) return 0;
    reply=(radar_client_path_result_t){.start=leg.start,.goal=leg.goal,.waypoint_count=(uint8_t)(count-1U)};
    memcpy(reply.waypoints,ids+1,count-1U);
    return 1;
}

static uint32_t near(float first,float second)
{
    return fabsf(first-second)<.001f;
}

static void qr_case(uint8_t zone,uint32_t blocked)
{
    static const uint8_t inbound2[]={0,2}, outbound2[]={2,12,14}, outboundBlocked[]={2,4,14};
    static const uint8_t inbound1[]={4,24,20,0,2}, outbound1[]={2,0,20,24,14};
    const uint8_t *arrive=zone==1U?inbound1:inbound2;
    const uint8_t *depart=zone==1U?outbound1:(blocked?outboundBlocked:outbound2);
    const uint32_t count=zone==1U?5U:2U;
    radar_client_path_result_t approach;
    uint32_t i,turns=0, found=0;
    CHECK(fixture(depart,zone==1U?5U:3U,90,90));
    map.occupied_mask=blocked?(1U<<7):((1U<<3)|(1U<<12));
    map.context.zone=map.context.start_id=zone;
    approach=(radar_client_path_result_t){.start=arrive[0],.goal=2U,.waypoint_count=(uint8_t)(count-1U)};
    memcpy(approach.waypoints,arrive+1,count-1U);
    CHECK(Zone2NavPath_Station(arrive[0],&geometry.actual));
    CHECK(Zone2NavPath_Station(14U,&geometry.terminal));
    v9_revision=17;v9_locked=1;v9_committed=map.occupied_mask;
    diag[di++]=Zone2NavPath_PrepareQr(&map,1U,&approach,&reply,&geometry,&route,&plan); CHECK(diag[di-1]==ZONE2_NAV_OK);
    g_zone2_astar_sweep_fallback_mask=0;
    CHECK(Zone2MotionReference_PrepareRoute(&plan,&reference,&route));

    for(i=0;i<reference.span_count;i++){
        Zone2MotionSpan *sp=&reference.spans[i];
        if(sp->kind==SPAN_LINE || sp->kind==SPAN_S_LINE){
            if(near(sp->data.line.to.x_mm,1200) && near(sp->data.line.to.y_mm,300)){
                CHECK(near(sp->data.line.exit,route.qr_stop?0:300));
                found++;
            }
        }
    }
    CHECK(found || (zone==2 && !blocked));
}
static void line(uint32_t id,float len,float heading,float want){
    static const uint8_t ids[]={22,0};
    FusionMotionVector last,prev;
    Zone2MotionSection *sec;
    uint32_t n;
    CHECK(fixture(ids,2,heading,heading));
    plan=(FusionPlan){0};
    route=(Zone2NavRoute){0};
    route.visited_mask=1;
    plan.input.config=geometry.config;
    plan.input.config.body_length_mm=283;plan.input.config.body_width_mm=253;
    plan.input.config.geometry=g_chassis_geometry;
    plan.input.identity=(FusionIdentity){21,2,17,5,id,1};
    plan.input.model_only=1;
    plan.input.count=2;plan.input.speed_mm_s[0]=1600;
    plan.input.points[0]=(FusionPoint){300,300};
    plan.input.points[1]=(FusionPoint){300+len,300};
    {static FusionInput copy;copy=plan.input;CHECK(FusionReference_PrepareRadar(&plan,&copy,0,0));}
    if(!plan.valid)return;
    CHECK(Zone2MotionReference_PrepareRoute(&plan,&reference,&route));
    if(!reference.section_count)return;
    n=reference.section_count-1;sec=&reference.sections[n];
    CHECK(Zone2MotionReference_Sample(&reference,n,sec->duration_ms,&last));
    CHECK(Zone2MotionReference_Sample(&reference,n,sec->duration_ms-1,&prev));
    CHECK(near(last.x,300+want) && near(last.y,300));
    CHECK(fabsf(last.x-prev.x)<.05f);
}
static void arrival(void){
    static Zone2NavSchedule s;
    FusionObservation pose={0};
    s.map=map;s.run_id=map.context.run_id;s.layout_id=map.context.layout_id;
    s.start_id=map.context.start_id;s.session=9;s.leg=7;s.phase=ZONE2_SCHEDULE_ACTIVE;
    s.route.completed_legs=1;s.geometry=geometry;
    pose.identity=(FusionIdentity){s.run_id,s.start_id,map.context.map_generation,s.layout_id,8,1};
    s.plan.input.identity=pose.identity;
    pose.valid=1;pose.feedback_source=FUSION_MEASURED_FEEDBACK;pose.sample_ms=1000;
    pose.position=(FusionPoint){175,170};pose.heading_deg=175;
    CHECK(!Zone2NavPath_InsideReturn(s.start_id,pose.position,pose.heading_deg,5,1,1));
    CHECK(!Zone2NavSchedule_Arrive(&s,9,true,&pose,1000));
    pose.stopped=1;
    CHECK(!Zone2NavSchedule_Arrive(&s,9,true,&pose,1300));
    CHECK(!Zone2NavSchedule_Arrive(&s,10,true,&pose,1000));
    CHECK(Zone2NavSchedule_Arrive(&s,9,true,&pose,1000));
    CHECK(s.phase==ZONE2_SCHEDULE_DONE && s.leg==8);
}
void test_entry(void){
    line(8,960,0,960);line(8,961,0,941);line(8,1000,180,980);
    line(8,1200,90,1200);line(8,1200,-90,1200);line(7,1100,0,1100);
    qr_case(2,1);qr_case(2,0);qr_case(1,0);
    arrival();CHECK(!unexpected_calls);
}
