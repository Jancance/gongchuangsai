#include "zone2_motion_reference.h"
#include "zone2_nav_schedule.h"
#include "radar_zone_config.h"
#include <string.h>

volatile uint32_t checks, failures, first_failure;
#define CHECK(id, condition) do { checks++; if (!(condition)) { failures++; if (!first_failure) first_failure=(id); } } while (0)

static RadarObserverMap published_map;
static RadarObserverPathReply published_reply;
static RadarObserverStatus status;
static uint32_t scans, requests, cancellations;
static uint8_t scan_allowed, map_available, reply_available;

bool RadarObserver_StartScan(uint32_t run, uint8_t zone, uint32_t layout)
{
    scans++;
    return scan_allowed && run==21U && zone>=1U && zone<=2U && layout==2U;
}

bool RadarObserver_GetMap(uint32_t run, RadarObserverMap *map)
{
    if (!map_available || run!=published_map.identity.run_id) return false;
    *map=published_map;
    return true;
}

bool RadarObserver_RequestPath(const RadarObserverMapIdentity *map, uint8_t start, uint8_t goal)
{
    requests++;
    return Zone2NavPath_ContextMatches(map,&published_map.identity) &&
        start==published_reply.path.start && goal==published_reply.path.goal;
}

bool RadarObserver_GetPathReply(const RadarObserverMapIdentity *map, uint8_t start, uint8_t goal,
    RadarObserverPathReply *reply)
{
    if (!reply_available || !Zone2NavPath_ContextMatches(map,&published_reply.identity) ||
        start!=published_reply.path.start || goal!=published_reply.path.goal) return false;
    *reply=published_reply;
    return true;
}

void RadarObserver_GetStatus(RadarObserverStatus *out)
{
    *out=status;
}

void RadarObserver_Cancel(void)
{
    cancellations++;
    map_available=0U;
}

static FusionConfig config(void)
{
    FusionConfig c={0};
    c.position_budget_mm=5.0f; c.heading_budget_deg=1.0f;
    c.position_tolerance_mm=5.0f; c.max_error_mm=5.0f;
    c.stop_speed_mm_s=2.0f; c.stop_omega_deg_s=1.5f;
    c.start_heading_deg=90.0f; c.goal_heading_deg=90.0f;
    c.acceleration_hint_mm_s2=2500.0f; c.cross_gain_s=1.0f;
    c.lateral_cap_mm_s=40.0f; c.preview_s=0.05f;
    c.wheel_limit_rpm=640.0f; c.heading_reserve_rpm=20.0f;
    c.speed_state_margin_mm_s=5.0f; c.max_age_ms=200U;
    return c;
}

static RadarObserverMapIdentity identity(uint8_t zone)
{
    return (RadarObserverMapIdentity){21U,17U,2U,5U,4U,zone,1U,zone};
}

static void fixture(uint8_t zone, uint8_t start, uint8_t goal)
{
    memset(&published_map,0,sizeof(published_map));
    memset(&published_reply,0,sizeof(published_reply));
    memset(&status,0,sizeof(status));
    scan_allowed=1U; map_available=0U; reply_available=0U;
    published_map.identity=identity(zone);
    published_map.valid=1U; published_map.status.map_valid=1U; published_map.status.stage=8U;
    published_reply.identity=published_map.identity;
    published_reply.status.path_valid=1U; published_reply.status.stage=8U;
    published_reply.path.start=start; published_reply.path.goal=goal;
    published_reply.path.request_sequence=33U;
}

volatile unsigned failed_mask[3];
static unsigned fixture_zone;
#undef CHECK
#define CHECK(id, condition) do { checks++; if (!(condition)) { failures++; failed_mask[fixture_zone]|=1U<<(id); if (!first_failure) first_failure=(id); } } while (0)

static void exercise(uint8_t zone)
{
    static Zone2NavSchedule s;
    static Zone2MotionReference trajectory;
    FusionConfig cfg=config();
    FusionObservation pose={0};
    uint32_t i,j,t,found=0;
    uint8_t start=zone==1?4:0;
    FusionMotionVector before,at,after;
    memset(&s,0,sizeof(s));
    fixture_zone=zone;
    requests=0U;
    fixture(zone,start,2U);
    map_available=1U;
    published_reply.path.waypoint_count=1U;
    published_reply.path.waypoints[0]=2U;
    pose.valid=1U;pose.feedback_source=FUSION_MEASURED_FEEDBACK;
    pose.identity=(FusionIdentity){21U,zone,0U,2U,0U,0U};
    pose.sample_ms=1000U;pose.heading_deg=zone==1?90:0;
    Zone2NavPath_Station(start,&pose.position);
    CHECK(1,Zone2NavSchedule_Start(&s,21U,zone,2U,true,&cfg,2000.0f));
    CHECK(2,Zone2NavSchedule_Poll(&s,&pose,1000U)==ZONE2_SCHEDULE_REPLY);
    reply_available=1U;
    CHECK(3,Zone2NavSchedule_Poll(&s,&pose,1000U)==ZONE2_SCHEDULE_REQUEST && !s.plan.valid);
    published_reply.path.start=2U;published_reply.path.goal=14U;
    published_reply.path.waypoint_count=2U;
    published_reply.path.waypoints[0]=12U;published_reply.path.waypoints[1]=14U;
    reply_available=0U;
    CHECK(4,Zone2NavSchedule_Poll(&s,&pose,1000U)==ZONE2_SCHEDULE_REPLY &&
        Zone2NavSchedule_Poll(&s,&pose,1000U)==ZONE2_SCHEDULE_REPLY && !s.plan.valid);
    reply_available=1U;
    CHECK(5,Zone2NavSchedule_Poll(&s,&pose,1000U)==ZONE2_SCHEDULE_READY &&
        s.route.completed_legs==2U && s.route.qr_edge);
    CHECK(6,Zone2MotionReference_PrepareRoute(&s.plan,&trajectory,&s.route));
    for(i=0;i<trajectory.section_count;i++) {
        const Zone2MotionSection *sec=&trajectory.sections[i];
        t=0;
        for(j=0;j<sec->span_count;j++) {
            const Zone2MotionSpan *span=&trajectory.spans[sec->first_span+j];
            t+=span->duration_ms;
            if(t<5 || t+5>=sec->duration_ms)continue;
            if(!Zone2MotionReference_Sample(&trajectory,i,t,&at) ||
               fabsf(at.x-1200.0f)>.05f || fabsf(at.y-350.0f)>.05f)continue;
            found++;
            CHECK(7,Zone2MotionReference_Sample(&trajectory,i,t-5,&before) &&
                    Zone2MotionReference_Sample(&trajectory,i,t+5,&after));
            CHECK(8,fabsf(at.y-before.y-2.0f)<.04f && fabsf(after.y-at.y-2.0f)<.04f &&
                    fabsf(at.yaw-1.5707963f)<.0001f);
        }
    }
    CHECK(9,found>0U);
    CHECK(10,Zone2NavSchedule_BeginLeg(&s,&s.plan.input.identity,1U,1000U));
    CHECK(11,Zone2NavSchedule_Poll(&s,&pose,1000U)==ZONE2_SCHEDULE_ACTIVE && requests==2U);
    pose.identity=s.plan.input.identity;
    pose.position=s.geometry.terminal;pose.stopped=1U;
    CHECK(12,Zone2NavSchedule_Arrive(&s,1U,true,&pose,1000U) && s.leg==2U);
    CHECK(13,Zone2NavSchedule_RetryQr(&s,1U,&pose,1000U) && s.leg==1U);
    published_reply.path.start=14U;published_reply.path.goal=2U;
    published_reply.path.waypoint_count=2U;
    published_reply.path.waypoints[0]=12U;published_reply.path.waypoints[1]=2U;
    CHECK(14,Zone2NavSchedule_Poll(&s,&pose,1000U)==ZONE2_SCHEDULE_REPLY);
    pose.heading_deg=90.0f;
    CHECK(15,Zone2NavSchedule_Poll(&s,&pose,1000U)==ZONE2_SCHEDULE_READY && !s.route.completed_legs);
    CHECK(16,Zone2NavSchedule_BeginLeg(&s,&s.plan.input.identity,2U,1000U));
    pose.identity=s.plan.input.identity;pose.position=s.geometry.terminal;
    CHECK(17,Zone2NavSchedule_Arrive(&s,2U,true,&pose,1000U) && s.leg==1U);
    published_reply.path.start=2U;published_reply.path.goal=14U;
    published_reply.path.waypoints[0]=12U;published_reply.path.waypoints[1]=14U;
    CHECK(18,Zone2NavSchedule_Poll(&s,&pose,1000U)==ZONE2_SCHEDULE_REPLY);
    CHECK(19,Zone2NavSchedule_Poll(&s,&pose,1000U)==ZONE2_SCHEDULE_READY &&
        s.route.completed_legs==1U && s.route.qr_edge);
    CHECK(20,Zone2MotionReference_PrepareRoute(&s.plan,&trajectory,&s.route));
    CHECK(21,Zone2NavSchedule_BeginLeg(&s,&s.plan.input.identity,3U,1000U));
    pose.identity=s.plan.input.identity;pose.position=s.geometry.terminal;
    CHECK(22,Zone2NavSchedule_Arrive(&s,3U,true,&pose,1000U) && s.leg==2U);
    CHECK(23,!Zone2NavSchedule_RetryQr(&s,3U,&pose,1000U));
    {
        Zone2NavGeometry geometry=s.geometry;
        Zone2NavMap map=s.map;
        map.occupied_mask|=1U<<7;
        Zone2NavPath_Station(start,&geometry.actual);
        CHECK(24,Zone2NavPath_PrepareQr(&map,1U,&s.qr_approach,&published_reply,
                    &geometry,&s.route,&s.plan)!=ZONE2_NAV_OK);
        published_reply.path.waypoints[0]=4U;
        CHECK(25,Zone2NavPath_PrepareQr(&map,1U,&s.qr_approach,&published_reply,
                    &geometry,&s.route,&s.plan)==ZONE2_NAV_OK);
        CHECK(26,s.route.qr_stop && s.route.qr_edge &&
            s.plan.input.points[s.route.qr_edge].y_mm==300.0f &&
            !(s.route.visited_mask&(1U<<7)));
        CHECK(27,Zone2MotionReference_PrepareRoute(&s.plan,&trajectory,&s.route));
        for(i=0,found=0;i<trajectory.section_count;i++) {
            const Zone2MotionSection *sec=&trajectory.sections[i];
            const Zone2MotionSpan *last=&trajectory.spans[sec->first_span+sec->span_count-1U];
            if((last->kind==SPAN_LINE || last->kind==SPAN_S_LINE) &&
               last->data.line.to.x_mm==1200.0f && last->data.line.to.y_mm==300.0f &&
               last->data.line.exit==0.0f)found++;
        }
        CHECK(28,found==1U);
    }
}

void test_entry(void)
{
    exercise(1U);
    exercise(2U);
}