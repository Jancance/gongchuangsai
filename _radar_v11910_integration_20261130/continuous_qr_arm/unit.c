#include "zone2_motion_reference.h"
#include "zone2_nav_schedule.h"
#include "radar_zone_config.h"
#include <string.h>
#include <math.h>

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
        CHECK(26,s.route.qr_edge &&
            s.plan.input.points[s.route.qr_edge].y_mm==300.0f &&
            !(s.route.visited_mask&(1U<<7)));
        CHECK(27,Zone2MotionReference_PrepareRoute(&s.plan,&trajectory,&s.route));
        for(i=0,found=0;i<trajectory.section_count;i++) {
            const Zone2MotionSection *sec=&trajectory.sections[i];
            for(j=0,t=0;j+1U<sec->span_count;j++) {
                const Zone2MotionSpan *span=&trajectory.spans[sec->first_span+j];
                t+=span->duration_ms;
                if(!Zone2MotionReference_Sample(&trajectory,i,t,&at) ||
                   fabsf(at.x-1200.0f)>.05f || fabsf(at.y-300.0f)>.05f)continue;
                found++;
                CHECK(29,Zone2MotionReference_Sample(&trajectory,i,t-5,&before) &&
                    Zone2MotionReference_Sample(&trajectory,i,t+5,&after) &&
                    fabsf(at.x-before.x-2.0f)<.04f && fabsf(after.x-at.x-2.0f)<.04f &&
                    fabsf(at.y-before.y)<.04f && fabsf(after.y-at.y)<.04f &&
                    fabsf(at.yaw-1.5707963f)<.0001f);
            }
        }
        CHECK(28,zone==1U?!found:found>0U);
    }
}

static void exercise_scan_directions(uint8_t zone,uint32_t blocked,uint32_t from_north)
{
    static Zone2NavRoute route;
    static FusionPlan plan;
    static Zone2MotionReference trajectory;
    const uint8_t start=zone==1U?4U:0U;
    const int arrival=zone==1U?-1:1;
    const float scan_y=blocked?300.0f:350.0f;
    Zone2NavMap map={0};
    Zone2NavGeometry geometry={0};
    RadarObserverPathReply approach,departure;
    const int direction=1;
    fixture_zone=zone;
    fixture(zone,start,2U);
    map.valid=1U;
    map.context=published_map.identity;
    map.occupied_mask=blocked?1U<<7:0U;
    approach=published_reply;
    approach.path.waypoint_count=from_north?3U:1U;
    approach.path.waypoints[0]=from_north?14U:2U;
    approach.path.waypoints[1]=12U;
    approach.path.waypoints[2]=2U;
    departure=published_reply;
    departure.path.start=2U;
    departure.path.goal=14U;
    departure.path.waypoint_count=2U;
    departure.path.waypoints[1]=14U;
    geometry.config=config();
    geometry.speed_mm_s=2000.0f;
    Zone2NavPath_Station(start,&geometry.actual);
    Zone2NavPath_Station(14U,&geometry.terminal);
    {
        unsigned i,j,stopped=0U,moving=0U;
        const uint32_t reverse=direction!=arrival;
        departure.path.waypoint_count=2U;
        departure.path.waypoints[0]=from_north?12U:4U;
        departure.path.waypoints[1]=14U;
        const Zone2NavPathResult result=Zone2NavPath_PrepareQr(&map,1U,&approach,&departure,
            &geometry,&route,&plan);
        CHECK(24,result==ZONE2_NAV_OK);
        if(result!=ZONE2_NAV_OK)return;
        CHECK(25,route.qr_edge && route.qr_stop==reverse &&
            plan.input.points[route.qr_edge].y_mm==scan_y &&
            (from_north?plan.input.points[route.qr_edge+1U].y_mm>scan_y:
                        plan.input.points[route.qr_edge+1U].x_mm>1200.0f));
        if(!from_north) {
            const FusionPoint previous=plan.input.points[route.qr_edge-2U];
            CHECK(23,(previous.x_mm-1200.0f)*arrival<0.0f);
        }
        CHECK(26,Zone2MotionReference_PrepareRoute(&plan,&trajectory,&route));
        for(i=0;i<trajectory.section_count;i++) {
            const Zone2MotionSection *section=&trajectory.sections[i];
            unsigned tick=0U;
            for(j=0;j<section->span_count;j++) {
                FusionMotionVector point,previous,next;
                tick+=trajectory.spans[section->first_span+j].duration_ms;
                if(!Zone2MotionReference_Sample(&trajectory,i,tick,&point) ||
                   fabsf(point.x-1200.0f)>.05f || fabsf(point.y-scan_y)>.05f)continue;
                CHECK(27,fabsf(point.yaw-1.5707963f)<.0001f);
                if(tick==section->duration_ms && !section->terminal) {
                    stopped++;
                    CHECK(28,Zone2MotionReference_Sample(&trajectory,i,tick-5U,&previous) &&
                            hypotf(point.x-previous.x,point.y-previous.y)<.1f);
                    CHECK(29,Zone2MotionReference_Sample(&trajectory,i+1U,30U,&next) &&
                            (from_north?next.y>point.y:next.x>point.x));
                } else if(tick>5 && tick+5<section->duration_ms) {
                    moving++;
                    CHECK(30,Zone2MotionReference_Sample(&trajectory,i,tick-5,&previous) &&
                             Zone2MotionReference_Sample(&trajectory,i,tick+5,&next) &&
                             fabsf((point.x-previous.x)*direction-2.0f)<.04f &&
                             fabsf((next.x-point.x)*direction-2.0f)<.04f);
                }
            }
        }
        CHECK(31,reverse?(stopped==1U && !moving):(moving==1U && !stopped));
        if(zone==2U) {
            const Zone2MotionSection *section=&trajectory.sections[0];
            unsigned k,turns=0U;
            for(k=0U;k<section->span_count;k++) {
                const Zone2MotionSpan *span=&trajectory.spans[section->first_span+k];
                if(span->kind==SPAN_BLEND && span->data.blend.delta_rad!=0.0f) {
                    CHECK(15,fabsf(span->data.blend.delta_rad-1.5707963f)<.0001f);
                    CHECK(16,k>0U && k+1U<section->span_count);
                    turns++;
                }
            }
            CHECK(17,turns==(blocked?0U:1U));
            if(blocked) {
                const unsigned turn_section=1U;
                const Zone2MotionSection *spin=&trajectory.sections[turn_section];
                FusionMotionVector start_line,in_line;
                CHECK(19,trajectory.section_count>turn_section+1U &&
                    spin->span_count==1U && spin->rolling_turn_exit &&
                    trajectory.spans[spin->first_span].kind==SPAN_TURN);
                const FusionPoint center={240.0f,240.0f};
                CHECK(11,Zone2MotionReference_CanRollFromTurn(&trajectory,turn_section,center,87.5f,88,6));
                CHECK(12,!Zone2MotionReference_CanRollFromTurn(&trajectory,turn_section,center,86.9f,88,6));
                CHECK(13,!Zone2MotionReference_CanRollFromTurn(&trajectory,turn_section,center,88,86.9f,6));
                CHECK(14,!Zone2MotionReference_CanRollFromTurn(&trajectory,turn_section,center,88,88,8.1f));
                CHECK(15,!Zone2MotionReference_CanRollFromTurn(&trajectory,turn_section,center,88,88,-6));
                CHECK(16,!Zone2MotionReference_CanRollFromTurn(&trajectory,0,center,88,88,6));
                CHECK(17,!Zone2MotionReference_CanRollFromTurn(&trajectory,turn_section,
                    (FusionPoint){243.0f,240.0f},88,88,6));
                CHECK(20,Zone2MotionReference_Sample(&trajectory,turn_section+1U,0U,&start_line) &&
                    Zone2MotionReference_Sample(&trajectory,turn_section+1U,80U,&in_line) &&
                    fabsf(start_line.x-240.0f)<.05f && fabsf(start_line.y-240.0f)<.05f &&
                    in_line.x>start_line.x && fabsf(in_line.yaw-1.5707963f)<.0001f);
            } else CHECK(19,!section->rolling_turn_exit);
            if(!blocked) {
                FusionMotionVector at;
                unsigned tick=0U,scan_in_first=0U;
                for(k=0U;k<section->span_count;k++) {
                    tick+=trajectory.spans[section->first_span+k].duration_ms;
                    if(Zone2MotionReference_Sample(&trajectory,0U,tick,&at) &&
                       fabsf(at.x-1200.0f)<.05f && fabsf(at.y-350.0f)<.05f &&
                       tick<section->duration_ms)scan_in_first=1U;
                }
                CHECK(18,scan_in_first);
            }
        }
    }
    if(zone==2U && !blocked) {
        map.occupied_mask=1U<<6;
        CHECK(21,Zone2NavPath_PrepareQr(&map,1U,&approach,&departure,
            &geometry,&route,&plan)==ZONE2_NAV_OK);
        CHECK(22,route.qr_stop && route.qr_edge &&
            plan.input.points[route.qr_edge].y_mm==350.0f &&
            Zone2MotionReference_PrepareRoute(&plan,&trajectory,&route));
    }
    if(zone==2U && blocked) {
        FusionInput *in=&route.reference;
        in->count=3U;
        in->config.start_heading_deg=90.0f;
        in->points[0]=(FusionPoint){1175.0f,300.0f};
        in->points[1]=(FusionPoint){1200.0f,300.0f};
        in->points[2]=(FusionPoint){1225.0f,300.0f};
        in->speed_mm_s[0]=in->speed_mm_s[1]=400.0f;
        route.qr_edge=1U;
        route.entry_needed=0U;
        CHECK(21,!route.qr_stop && FusionReference_Prepare(&plan,in,0));
        CHECK(22,Zone2MotionReference_PrepareRoute(&plan,&trajectory,&route) &&
            route.qr_stop && trajectory.section_count==2U);
    }
}

static void exercise_split_turns(void)
{
    static Zone2NavRoute route;
    static FusionPlan plan;
    static Zone2MotionReference trajectory;
    Zone2NavMap map={0};
    Zone2NavLeg leg;
    Zone2NavGeometry geometry={0};
    RadarObserverPathReply reply;
    unsigned scenario;
    fixture_zone=1U;
    fixture(1U,14U,10U);
    map.valid=1U;
    map.context=published_map.identity;
    reply=published_reply;
    Zone2NavPath_Leg(1U,2U,&leg);
    Zone2NavPath_Station(14U,&geometry.actual);
    Zone2NavPath_Station(10U,&geometry.terminal);
    geometry.config=config();
    geometry.config.goal_heading_deg=-90.0f;
    geometry.speed_mm_s=1600.0f;
    for(scenario=0;scenario<3U;scenario++) {
        unsigned k,moving=0U,standing=0U;
        float heading=90.0f;
        Zone2NavPathResult result;
        reply.path.waypoint_count=scenario==2U?1U:4U;
        reply.path.waypoints[0]=scenario==2U?10U:4U;
        reply.path.waypoints[1]=2U;
        reply.path.waypoints[2]=12U;
        reply.path.waypoints[3]=10U;
        result=Zone2NavPath_PrepareRadarLeg(&map,&leg,3U,&reply,&geometry,&route,&plan);
        CHECK(1U,result==ZONE2_NAV_OK);
        if(result!=ZONE2_NAV_OK)continue;
        if(scenario==1U)route.corner_mask&=~(1UL<<3U);
        CHECK(2U,Zone2MotionReference_PrepareRoute(&plan,&trajectory,&route));
        for(k=0U;k<trajectory.span_count;k++) {
            const Zone2MotionSpan *span=&trajectory.spans[k];
            if(span->kind==SPAN_TURN) {
                CHECK(3U,fabsf(fabsf(span->data.turn.delta_rad)-1.5707963f)<.0001f);
                heading+=span->data.turn.delta_rad*57.2957795f;
                standing++;
            }
            if(span->kind==SPAN_BLEND && span->data.blend.delta_rad!=0.0f) {
                CHECK(4U,fabsf(fabsf(span->data.blend.delta_rad)-1.5707963f)<.0001f);
                CHECK(5U,k && k+1U<trajectory.span_count);
                heading+=span->data.blend.delta_rad*57.2957795f;
                moving++;
            }
        }
        CHECK(6U,moving==2U-scenario && standing==scenario);
        CHECK(7U,fabsf(remainderf(heading+90.0f,360.0f))<.001f);
        if(scenario!=0U) {
            const Zone2MotionSection *entry=&trajectory.sections[0];
            const Zone2MotionSpan *turn=&trajectory.spans[entry->first_span];
            float target=(turn->data.turn.start_rad+turn->data.turn.delta_rad)*57.2957795f;
            CHECK(9U,turn->kind==SPAN_TURN && entry->rolling_turn_exit);
            CHECK(10U,Zone2MotionReference_CanRollFromTurn(&trajectory,0U,geometry.actual,
                target-.5f,target-.5f,1.0f));
            CHECK(11U,!trajectory.sections[trajectory.section_count-1U].rolling_turn_exit);
        }
        if(scenario==0U) {
            float target,previous;
            unsigned j;
            k=0;
            for(j=0;j<trajectory.sections[0].span_count;j++) {
                const Zone2MotionSpan *span=&trajectory.spans[j];
                if(span->kind==SPAN_BLEND && span->data.blend.delta_rad!=0.0f &&
                   Zone2MotionReference_TurnTargets(&trajectory,0U,k,&target,&previous)==1U &&
                   fabsf(remainderf(target-previous,6.2831853f))>1.0f)break;
                k+=span->duration_ms;
            }
            CHECK(8U,j<trajectory.sections[0].span_count &&
                fabsf(fabsf(remainderf(target-previous,6.2831853f))-1.5707963f)<.0001f);
        }
    }
}

#if COMPETITION_HANDOFF_CASES
void competition_handoff_cases(void);
void competition_radar_wire_cases(void);
#endif

static void recovery_reply(uint8_t start,uint8_t goal,uint8_t code)
{
    published_reply.path.start=start;
    published_reply.path.goal=goal;
    published_reply.path.status=code;
    published_reply.path.waypoint_count=code?0U:1U;
    published_reply.path.waypoints[0]=goal;
    published_reply.status.path_valid=code==0U;
}

static void exercise_path_recovery(void)
{
    static Zone2NavSchedule s;
    const FusionConfig cfg=config();
    FusionObservation pose={0};
    uint32_t attempt,variant;
    fixture_zone=0U;
    pose.valid=1U;pose.feedback_source=FUSION_MEASURED_FEEDBACK;
    pose.identity=(FusionIdentity){21U,2U,0U,2U,0U,0U};
    pose.sample_ms=1000U;
    Zone2NavPath_Station(0U,&pose.position);
    for(variant=0U;variant<2U;variant++) {
        memset(&s,0,sizeof(s));
        requests=0U;
        fixture(2U,0U,2U);
        map_available=1U;
        CHECK(21,Zone2NavSchedule_Start(&s,21U,2U,2U,true,&cfg,1200.0f));
        reply_available=1U;
        for(attempt=0U;attempt<3U;attempt++) {
            recovery_reply(0U,2U,attempt==2U && !variant?0U:RADAR_PATH_UNREACHABLE);
            CHECK(22,Zone2NavSchedule_Poll(&s,&pose,1000U)==ZONE2_SCHEDULE_REPLY);
            CHECK(23,Zone2NavSchedule_Poll(&s,&pose,1000U)==ZONE2_SCHEDULE_REQUEST);
            CHECK(24,requests==attempt+1U && !s.plan.valid && Zone2NavSchedule_MapCurrent(&s));
        }
        if(!variant) {
            CHECK(25,s.qr_prefetch && s.qr_approach.path.waypoint_count==1U && !s.detour_tried);
        } else {
            CHECK(26,!s.qr_prefetch && s.detour_via==1U);
            recovery_reply(0U,1U,0U);
            CHECK(27,Zone2NavSchedule_Poll(&s,&pose,1000U)==ZONE2_SCHEDULE_REPLY);
            CHECK(28,Zone2NavSchedule_Poll(&s,&pose,1000U)==ZONE2_SCHEDULE_REQUEST);
            recovery_reply(1U,2U,0U);
            CHECK(29,Zone2NavSchedule_Poll(&s,&pose,1000U)==ZONE2_SCHEDULE_REPLY);
            CHECK(30,Zone2NavSchedule_Poll(&s,&pose,1000U)==ZONE2_SCHEDULE_REQUEST &&
                s.qr_prefetch && requests==5U && s.qr_approach.path.start==0U &&
                s.qr_approach.path.waypoint_count==2U &&
                s.qr_approach.path.waypoints[0]==1U && s.qr_approach.path.waypoints[1]==2U);
        }
        recovery_reply(2U,14U,0U);
        published_reply.path.waypoint_count=2U;
        published_reply.path.waypoints[0]=4U;
        published_reply.path.waypoints[1]=14U;
        CHECK(31,Zone2NavSchedule_Poll(&s,&pose,1000U)==ZONE2_SCHEDULE_REPLY);
        CHECK(20,Zone2NavSchedule_Poll(&s,&pose,1000U)==ZONE2_SCHEDULE_READY &&
            s.plan.valid && s.route.qr_edge && s.route.completed_legs==2U);
    }
}

void test_entry(void)
{
    exercise(1U);
    exercise(2U);
    exercise_scan_directions(1U,0U,0U);
    exercise_scan_directions(1U,0U,1U);
    exercise_scan_directions(2U,0U,0U);
    exercise_scan_directions(1U,1U,0U);
    exercise_scan_directions(2U,1U,0U);
    exercise_split_turns();
    exercise_path_recovery();
#if COMPETITION_HANDOFF_CASES
    competition_handoff_cases();
    competition_radar_wire_cases();
#endif
}
