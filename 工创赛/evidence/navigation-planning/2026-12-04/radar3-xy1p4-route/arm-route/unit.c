
#include "zone2_motion_reference.h"
#include "radar_zone_config.h"
#include <math.h>
#include <string.h>

volatile uint32_t checks, failures, first_failure, failed_mask[3];
#define CHECK(expression) do { checks++; if (!(expression)) { failures++; if (!first_failure) first_failure=__LINE__; } } while (0)

static const float rad = .01745329251994329577f;
static Zone2NavMap map;
static Zone2NavGeometry geometry;
static Zone2NavLeg leg;
static RadarObserverPathReply reply;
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
    reply=(RadarObserverPathReply){.identity=map.context};
    reply.status.path_valid=1;
    reply.status.stage=8;
    reply.path.start=leg.start;
    reply.path.goal=leg.goal;
    reply.path.request_sequence=33;
    reply.path.waypoint_count=count-1;
    memcpy(reply.path.waypoints,ids+1,count-1);
    return 1;
}

static uint32_t generate(void)
{
    return Zone2NavPath_PrepareRadarLeg(&map,&leg,3,&reply,&geometry,&route,&plan)==ZONE2_NAV_OK &&
           Zone2MotionReference_PrepareRoute(&plan,&reference,&route);
}

static uint32_t near(float first,float second)
{
    return fabsf(first-second)<.001f;
}

static uint32_t turns(const uint8_t *cells,const float *angles,uint32_t count)
{
    uint32_t found=0, i;
    for(i=0;i<reference.span_count;i++) {
        const Zone2MotionSpan *span=&reference.spans[i];
        if(span->kind==SPAN_TURN) {
            FusionPoint point;
            if(found>=count || !waypoint(cells[found],&point) ||
               !near(point.x_mm,span->data.turn.center.x_mm) ||
               !near(point.y_mm,span->data.turn.center.y_mm) ||
               !near(angles[found],span->data.turn.delta_rad/rad)) return 0;
            found++;
        } else if(span->kind==SPAN_BLEND && span->data.blend.delta_rad!=0.0f) return 0;
    }
    return found==count;
}

static void qr_case(uint8_t zone,uint32_t blocked)
{
    static const uint8_t inbound2[]={0,2}, outbound2[]={2,12,14}, outboundBlocked[]={2,4,14};
    static const uint8_t inbound1[]={4,24,20,0,2}, outbound1[]={2,0,20,24,14};
    const uint8_t *arrive=zone==1U?inbound1:inbound2;
    const uint8_t *depart=zone==1U?outbound1:(blocked?outboundBlocked:outbound2);
    const uint32_t count=zone==1U?5U:2U;
    RadarObserverPathReply approach;
    uint32_t i,turns=0, found=0;
    CHECK(fixture(depart,zone==1U?5U:3U,90,90));
    map.occupied_mask=blocked?(1U<<7):((1U<<3)|(1U<<12));
    map.context.zone=map.context.start_id=zone;
    reply.identity=map.context;
    approach=reply;
    approach.path.start=arrive[0];
    approach.path.goal=2U;
    approach.path.waypoint_count=count-1U;
    memcpy(approach.path.waypoints,arrive+1,count-1U);
    CHECK(Zone2NavPath_Station(arrive[0],&geometry.actual));
    CHECK(Zone2NavPath_Station(14U,&geometry.terminal));
    CHECK(Zone2NavPath_PrepareQr(&map,1U,&approach,&reply,&geometry,&route,&plan)==ZONE2_NAV_OK);
    CHECK(Zone2MotionReference_PrepareRoute(&plan,&reference,&route));
    CHECK(route.completed_legs==2U && route.qr_edge && route.qr_stop==(zone==1U));
    CHECK(near(plan.input.points[route.qr_edge].y_mm,blocked?300.0f:350.0f));
    for(i=0U;i<reference.section_count;i++)
        CHECK(reference.sections[i].rolling_turn_exit!=ZONE2_RADAR_STATIONARY_TURN);
    for(i=0U;i<reference.span_count;i++) {
        const Zone2MotionSpan *span=&reference.spans[i];
        if(span->kind==SPAN_TURN || (span->kind==SPAN_BLEND && span->data.blend.delta_rad!=0)) turns++;
        if((span->kind==SPAN_LINE || span->kind==SPAN_S_LINE) &&
           near(span->data.line.to.x_mm,1200.0f) &&
           near(span->data.line.to.y_mm,blocked?300.0f:350.0f)) {
            found++;
            CHECK(near(span->data.line.heading_rad/rad,90.0f));
            CHECK(near(span->data.line.exit,route.qr_stop?0.0f:400.0f));
        }
    }
    CHECK(turns==(zone==2U) && found);
}

#ifdef COMPETITION_HANDOFF_CASES
void competition_handoff_cases(void);
#endif

void test_entry(void)
{
    static const uint8_t straight[]={0,20}, both[]={14,24,20,10}, single[]={14,24,22},
        none[]={14,12,10}, unqualified[]={14,13,16}, repeat[]={14,24,14,24}, storage[]={22,12,14}, dockBack[]={20,0};
    static const float cw[]={-90,-90}, ccw[]={90};
    uint32_t i, blends=0;

    CHECK(fixture(straight,2,90,90) && generate());
    CHECK(plan.input.count==2 && reference.span_count==1 &&
          near(reference.spans[0].data.line.from.x_mm,reference.spans[0].data.line.to.x_mm));
    CHECK(fixture(both,4,90,-90) && generate());
    CHECK(turns((const uint8_t[]){24,20},cw,2));
    CHECK(reference.section_count==5 && reference.span_count==5);
    for(i=0;i<reference.section_count;i++) {
        const Zone2MotionSpan *span=&reference.spans[reference.sections[i].first_span];
        if(span->kind==SPAN_TURN) {
            const Zone2MotionSpan *before=&reference.spans[reference.sections[i-1].first_span];
            const Zone2MotionSpan *after=&reference.spans[reference.sections[i+1].first_span];
            CHECK(near(before->data.line.exit,0) && near(after->data.line.entry,0));
            CHECK(near(before->data.line.to.x_mm,span->data.turn.center.x_mm) &&
                  near(before->data.line.to.y_mm,span->data.turn.center.y_mm) &&
                  near(after->data.line.from.x_mm,span->data.turn.center.x_mm) &&
                  near(after->data.line.from.y_mm,span->data.turn.center.y_mm));
            CHECK(Zone2MotionReference_CanRollFromTurn(&reference,i,span->data.turn.center,
                (span->data.turn.start_rad+span->data.turn.delta_rad)/rad+1.0f,90.0f,1.5f));
            CHECK(!Zone2MotionReference_CanRollFromTurn(&reference,i,span->data.turn.center,
                (span->data.turn.start_rad+span->data.turn.delta_rad)/rad+1.01f,90.0f,1.5f));
            CHECK(!Zone2MotionReference_CanRollFromTurn(&reference,i,span->data.turn.center,
                (span->data.turn.start_rad+span->data.turn.delta_rad)/rad,90.0f,1.51f));
        }
    }
    CHECK(fixture(both,4,90,180) && generate());
    CHECK(turns((const uint8_t[]){24},ccw,1));
    CHECK(fixture(both,4,90,90) && generate());
    CHECK(turns(0,0,0));
    for(i=0;i<reference.span_count;i++) if(reference.spans[i].kind==SPAN_BLEND) blends++;
    CHECK(blends==2);
    CHECK(fixture(single,3,90,-90) && generate());
    CHECK(turns((const uint8_t[]){14,24},cw,2));
    CHECK(fixture(none,3,90,-90) && generate());
    CHECK(turns((const uint8_t[]){14,10},cw,2));
    CHECK(fixture(unqualified,3,90,0) && generate());
    CHECK(turns((const uint8_t[]){14},cw,1));
    CHECK(fixture(straight,2,0,90) && generate());
    CHECK(turns((const uint8_t[]){0},ccw,1));
    CHECK(fixture(repeat,4,0,90));
    CHECK(Zone2NavPath_PrepareRadarLeg(&map,&leg,3,&reply,&geometry,&route,&plan)==ZONE2_NAV_REPEAT);
    CHECK(fixture(straight,2,90,90));
    geometry.actual=(FusionPoint){150.0f,150.0f};
    CHECK(generate() && reference.span_count==2 && route.entry_needed);
    CHECK(near(reference.spans[1].data.line.from.x_mm,350) &&
          near(reference.spans[1].data.line.to.x_mm,350));
    CHECK(fixture(dockBack,2,90,90));
    geometry.terminal=(FusionPoint){150,150};
    CHECK(generate() && plan.input.count==3);
    CHECK(near(plan.input.points[1].x_mm,350) && near(plan.input.points[1].y_mm,240));
    CHECK(fixture(storage,3,180,90));
    geometry.actual=(FusionPoint){1190,2062};
    CHECK(generate() && route.entry_needed && reference.spans[1].kind==SPAN_TURN);
    CHECK(near(reference.spans[0].data.line.to.y_mm,2000) &&
          near(reference.spans[0].data.line.heading_rad/rad,-180) &&
          near(reference.spans[1].data.turn.center.y_mm,2000) &&
          near(reference.spans[1].data.turn.delta_rad/rad,-90));
    CHECK(fixture(straight,2,90,90));
    reply.path.waypoints[0]=2;
    CHECK(Zone2NavPath_PrepareRadarLeg(&map,&leg,3,&reply,&geometry,&route,&plan)==ZONE2_NAV_TERMINAL);
    CHECK(fixture(straight,2,90,90));
    reply.identity.scan_sequence++;
    CHECK(Zone2NavPath_PrepareRadarLeg(&map,&leg,3,&reply,&geometry,&route,&plan)==ZONE2_NAV_IDENTITY);
    CHECK(fixture(straight,2,90,90));
    reply.path.status=4;
    CHECK(Zone2NavPath_PrepareRadarLeg(&map,&leg,3,&reply,&geometry,&route,&plan)==ZONE2_NAV_STATUS);
    qr_case(2U,0U);
    qr_case(2U,1U);
    qr_case(1U,0U);
#ifdef COMPETITION_HANDOFF_CASES
    competition_handoff_cases();
#endif
}

