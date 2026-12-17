#include "app_config.h"
#include "zone2_nav_schedule.h"
#include "v9.h"
#include "vehicle_tuning.h"
#if APP_ZONE2_RADAR_NAV_ENABLE
#include "radar_zone_config.h"


#endif
#include <math.h>
#include <string.h>

#if APP_ZONE2_POSE_TRACE_ENABLE
#include <stddef.h>

#define ZONE2_ROUTE_TRACE_MAGIC 0x3152325AU
#define ZONE2_ROUTE_TRACE_CAPTURE 1U
#define ZONE2_ROUTE_TRACE_FROZEN 2U
#define ZONE2_ROUTE_TRACE_OBSERVED 1U
#define ZONE2_ROUTE_TRACE_BEGUN 2U
#define ZONE2_ROUTE_TRACE_ARRIVED 4U

typedef struct {
    uint32_t observed_elapsed_ms,begin_elapsed_ms,arrive_elapsed_ms,stop_source_ms,session;
    uint16_t sequence;
    uint8_t status,start,goal,count,source_leg,flags;
    uint8_t ids[24U];
} Zone2RouteTraceLeg;

typedef struct {
    uint32_t magic,state,fault,path_error,run_start_ms,final_elapsed_ms,grid_valid,occupied_mask;
    uint32_t run_id,map_generation,layout_id,link_generation,scan_sequence,completed_legs;
    uint8_t start_id,node_id,zone,final_phase;
    Zone2RouteTraceLeg legs[ZONE2_NAV_LEGS];
} Zone2RouteTrace;

typedef char Zone2RouteTraceLayout[
    sizeof(Zone2RouteTraceLeg)==52U && offsetof(Zone2RouteTraceLeg,sequence)==20U &&
    offsetof(Zone2RouteTraceLeg,ids)==28U && offsetof(Zone2RouteTrace,start_id)==56U &&
    offsetof(Zone2RouteTrace,legs)==60U && sizeof(Zone2RouteTrace)==476U ? 1 : -1];

volatile Zone2RouteTrace g_zone2_route_trace __attribute__((section(".bss.zone2_route_trace"),zero_init));

void Zone2NavSchedule_TraceStart(uint32_t now_ms)
{
    if(g_zone2_route_trace.state) return;
    g_zone2_route_trace.magic=ZONE2_ROUTE_TRACE_MAGIC;
    g_zone2_route_trace.run_start_ms=now_ms;
    g_zone2_route_trace.state=ZONE2_ROUTE_TRACE_CAPTURE;
}

void Zone2NavSchedule_TraceFreeze(const Zone2NavSchedule *s,uint32_t now_ms,
    uint32_t fault,uint32_t path_error,uint8_t final_phase)
{
    if(g_zone2_route_trace.state!=ZONE2_ROUTE_TRACE_CAPTURE) return;
    g_zone2_route_trace.fault=fault;
    g_zone2_route_trace.path_error=path_error;
    g_zone2_route_trace.final_elapsed_ms=now_ms-g_zone2_route_trace.run_start_ms;
    g_zone2_route_trace.completed_legs=s->leg;
    g_zone2_route_trace.final_phase=final_phase;
    g_zone2_route_trace.state=ZONE2_ROUTE_TRACE_FROZEN;
}

static void trace_map(const Zone2NavMap *map)
{
    if(g_zone2_route_trace.state!=ZONE2_ROUTE_TRACE_CAPTURE) return;
    g_zone2_route_trace.run_id=map->context.run_id;
    g_zone2_route_trace.map_generation=map->context.map_generation;
    g_zone2_route_trace.layout_id=map->context.layout_id;
    g_zone2_route_trace.start_id=map->context.start_id;
    g_zone2_route_trace.grid_valid=map->valid;
#if APP_ZONE2_RADAR_NAV_ENABLE
    g_zone2_route_trace.occupied_mask=map->occupied_mask;
    g_zone2_route_trace.link_generation=map->context.link_generation;
    g_zone2_route_trace.scan_sequence=map->context.scan_sequence;
    g_zone2_route_trace.node_id=map->context.node_id;
    g_zone2_route_trace.zone=map->context.zone;
#endif
}
#if APP_ZONE2_RADAR_NAV_ENABLE
static void trace_reply(uint32_t index,const radar_client_path_result_t *path,uint8_t source_leg,uint32_t now_ms)
{
    volatile Zone2RouteTraceLeg *record;
    uint32_t i;
    if(g_zone2_route_trace.state!=ZONE2_ROUTE_TRACE_CAPTURE) return;
    record=&g_zone2_route_trace.legs[index];
    record->observed_elapsed_ms=now_ms-g_zone2_route_trace.run_start_ms;
    record->sequence=path->request_sequence;
    record->status=path->status;
    record->start=path->start;record->goal=path->goal;
    record->count=path->waypoint_count;record->source_leg=source_leg;
    for(i=0U;i<RADAR_CLIENT_MAX_WAYPOINTS;i++) record->ids[i]=path->waypoints[i];
    record->flags|=ZONE2_ROUTE_TRACE_OBSERVED;
}
#else
static void trace_local(uint32_t index,const Zone2NavLeg *leg,uint32_t count,uint32_t now_ms)
{
    volatile Zone2RouteTraceLeg *record;
    if(g_zone2_route_trace.state!=ZONE2_ROUTE_TRACE_CAPTURE) return;
    record=&g_zone2_route_trace.legs[index];
    record->observed_elapsed_ms=now_ms-g_zone2_route_trace.run_start_ms;
    record->start=leg->start;record->goal=leg->goal;
    record->count=(uint8_t)count;record->source_leg=(uint8_t)(index+1U);
    record->flags|=ZONE2_ROUTE_TRACE_OBSERVED;
}
#endif
#endif

static bool same_identity(const FusionIdentity *a,const FusionIdentity *b)
{
    return a && a->run_id==b->run_id && a->start_id==b->start_id && a->map_version==b->map_version &&
        a->layout_id==b->layout_id && a->path_id==b->path_id && a->direction==b->direction;
}

static Zone2SchedulePhase fail(Zone2NavSchedule *s,Zone2NavPathResult error)
{
    s->phase=ZONE2_SCHEDULE_FAILED;s->error=error;s->plan.valid=0U;s->map.valid=0U;
#if APP_ZONE2_RADAR_NAV_ENABLE
    RadarObserver_Cancel();
#endif
    return s->phase;
}

bool Zone2NavSchedule_MapCurrent(const Zone2NavSchedule *s)
{
#if APP_ZONE2_RADAR_NAV_ENABLE && APP_ZONE2_LOCAL_ASTAR
    /* Local A* owns the validated opening map for this run. */
    return s && s->map.valid==1U && s->map.context.run_id==s->run_id &&
        s->map.context.layout_id==s->layout_id && s->map.context.start_id==s->start_id &&
        s->map.context.zone==s->start_id && s->map.context.map_generation &&
        (VEHICLE_RADAR_SCAN_ENABLE?(s->map.context.link_generation && s->map.context.node_id==RADAR_COMPETITION_NODE_ID):
        (v9_locked && V9_MapReady(s->start_id) && s->map.context.map_generation==v9_revision &&
         s->map.occupied_mask==v9_committed));
#elif APP_ZONE2_RADAR_NAV_ENABLE
    RadarObserverMap observed;
    return s && s->map.valid==1U && RadarObserver_GetMap(s->run_id,&observed) &&
        observed.valid==1U && observed.occupied_mask==s->map.occupied_mask &&
        Zone2NavPath_ContextMatches(&s->map.context,&observed.identity);
#else
    return s && s->map.valid==1U && s->map.context.run_id==s->run_id &&
        s->map.context.layout_id==s->layout_id && s->map.context.map_generation==s->layout_id &&
        s->map.context.start_id==s->start_id && (s->start_id==1U || s->start_id==2U);
#endif
}

static bool fresh_pose(const Zone2NavSchedule *s,const FusionObservation *pose,uint32_t now_ms)
{
    return pose && pose->valid==1U && !pose->continuity_lost && !pose->reasons &&
        pose->feedback_source==FUSION_MEASURED_FEEDBACK &&
        pose->identity.run_id==s->run_id && pose->identity.start_id==s->start_id &&
        pose->identity.layout_id==s->layout_id &&
        (uint32_t)(now_ms-pose->sample_ms)<=s->geometry.config.max_age_ms;
}

bool Zone2NavSchedule_Start(Zone2NavSchedule *s,uint32_t run_id,uint8_t start_id,
    uint32_t layout_id,bool start_authorized,const FusionConfig *config,float speed_mm_s)
{
    if(!s || (s->phase!=ZONE2_SCHEDULE_IDLE && s->phase!=ZONE2_SCHEDULE_DONE) ||
       !run_id || run_id==s->run_id || (start_id!=1U && start_id!=2U) || !layout_id || !start_authorized || !config ||
       !config->max_age_ms || config->max_age_ms>=0x80000000U || !(speed_mm_s>0.0f && speed_mm_s<=2000.0f))
        return false;
#if APP_ZONE2_RADAR_NAV_ENABLE
    if(VEHICLE_RADAR_SCAN_ENABLE){
        RadarObserverStatus status;
        RadarObserver_GetStatus(&status);
        if(!RadarObserver_StartScan(run_id,start_id,layout_id)) return false;
        s->radar_status_sequence=status.sequence;
    }
#endif
    s->run_id=run_id;s->layout_id=layout_id;s->start_id=start_id;s->leg=0U;s->session=0U;s->error=ZONE2_NAV_OK;
    s->geometry.config=*config;s->geometry.speed_mm_s=speed_mm_s;
    s->plan.valid=0U;
#if APP_ZONE2_RADAR_NAV_ENABLE
    s->map.valid=0U;s->phase=ZONE2_SCHEDULE_SCAN;
    if(!VEHICLE_RADAR_SCAN_ENABLE){
        if(!V9_MapReady(start_id))return false;
        memset(&s->map,0,sizeof(s->map));
        s->map.context.run_id=run_id;s->map.context.layout_id=layout_id;
        s->map.context.start_id=s->map.context.zone=start_id;
        s->map.context.map_generation=v9_revision;
        s->map.occupied_mask=v9_committed;s->map.valid=1U;
        s->phase=ZONE2_SCHEDULE_REQUEST;
#if APP_ZONE2_POSE_TRACE_ENABLE
        trace_map(&s->map);
#endif
    }
    s->qr_prefetch=0U;s->qr_retried=0U;s->qr_returning=0U;
    s->path_retries=0U;
#else
    s->map=(Zone2NavMap){{run_id,layout_id,layout_id,start_id},1U};
    s->phase=ZONE2_SCHEDULE_POSE;
#if APP_ZONE2_POSE_TRACE_ENABLE
    trace_map(&s->map);
#endif
#endif
    return true;
}

#if APP_ZONE2_RADAR_NAV_ENABLE
static uint32_t select_radar_leg(const Zone2NavSchedule *s,Zone2NavLeg *leg)
{
    if(!Zone2NavPath_Leg(s->start_id,s->leg,leg)) return 0U;
    if(s->leg>1U)return s->leg+1U;
    if(s->qr_returning)*leg=(Zone2NavLeg){14U,2U,90.0f,90.0f};
    else if(s->qr_prefetch)*leg=(Zone2NavLeg){2U,14U,90.0f,90.0f};
    return s->leg+1U;
}

#define ZONE2_PATH_DIRECT_RETRIES 2U
static bool radar_failed(const Zone2NavSchedule *s)
{
    RadarObserverStatus status;
    RadarObserver_GetStatus(&status);
    return status.sequence!=s->radar_status_sequence && status.error;
}
#endif

Zone2SchedulePhase Zone2NavSchedule_Poll(Zone2NavSchedule *s,const FusionObservation *pose,uint32_t now_ms)
{
    Zone2NavLeg leg;
    Zone2NavPathResult result;
#if APP_ZONE2_RADAR_NAV_ENABLE
    uint32_t path_id;
#endif
    if(s->phase==ZONE2_SCHEDULE_IDLE || s->phase>=ZONE2_SCHEDULE_DONE) return s->phase;
#if APP_ZONE2_RADAR_NAV_ENABLE
    if(s->phase==ZONE2_SCHEDULE_SCAN) {
        RadarObserverMap observed;
        const Zone2NavContext *id=&observed.identity;
        if(!RadarObserver_GetMap(s->run_id,&observed))
            return radar_failed(s)?fail(s,ZONE2_NAV_STATUS):s->phase;
        if(observed.valid!=1U || !observed.status.map_valid || observed.status.stage<5U ||
           observed.status.stage>8U || observed.status.error || (observed.occupied_mask&~0x1ffffffUL) ||
           id->run_id!=s->run_id || id->layout_id!=s->layout_id || !id->map_generation ||
           !id->link_generation || id->start_id!=s->start_id ||
           id->node_id!=RADAR_COMPETITION_NODE_ID || id->zone!=s->start_id)
            return fail(s,ZONE2_NAV_STALE_MAP);
        s->map=(Zone2NavMap){*id,observed.occupied_mask,1U};
#if APP_ZONE2_POSE_TRACE_ENABLE
        trace_map(&s->map);
#endif
        s->phase=ZONE2_SCHEDULE_REQUEST;
    }
#endif
    if(!Zone2NavSchedule_MapCurrent(s)) return fail(s,ZONE2_NAV_STALE_MAP);
    if(s->phase==ZONE2_SCHEDULE_ACTIVE) return s->phase;
    if(s->phase==ZONE2_SCHEDULE_READY) {
        if((uint32_t)(now_ms-s->prepared_sample_ms)<=s->geometry.config.max_age_ms) return s->phase;
        s->plan.valid=0U;s->phase=ZONE2_SCHEDULE_POSE;
    }
#if APP_ZONE2_RADAR_NAV_ENABLE
    path_id=select_radar_leg(s,&leg);
    if(!path_id) return fail(s,ZONE2_NAV_INPUT);
#if APP_ZONE2_LOCAL_ASTAR
    if(s->phase==ZONE2_SCHEDULE_REQUEST) {
        result=VEHICLE_RADAR_SCAN_ENABLE?Zone2NavPath_Search(s->map.occupied_mask,leg.start,leg.goal,&s->path):
            (V9_Path(leg.start,leg.goal,&s->path)?ZONE2_NAV_OK:ZONE2_NAV_GEOMETRY);
        if(result!=ZONE2_NAV_OK)return fail(s,result);
#else
    if(s->phase==ZONE2_SCHEDULE_REQUEST) {
        RadarObserverStatus status;
        RadarObserver_GetStatus(&status);
        if(!RadarObserver_RequestPath(&s->map.context,leg.start,leg.goal)) return s->phase;
        s->radar_status_sequence=status.sequence;
        s->phase=ZONE2_SCHEDULE_REPLY;
        return s->phase;
    }
    if(s->phase==ZONE2_SCHEDULE_REPLY) {
        RadarObserverPathReply reply;
        uint8_t path_status;
        if(!RadarObserver_GetPathReply(&s->map.context,leg.start,leg.goal,&reply))
            return radar_failed(s)?fail(s,ZONE2_NAV_STATUS):s->phase;
        path_status=reply.path.status;
        if(reply.status.stage<5U || reply.status.stage>8U || reply.status.error)
            return fail(s,ZONE2_NAV_STATUS);
        if(path_status) {
            const bool retryable=(path_status>=RADAR_PATH_START_OCCUPIED &&
                path_status<=RADAR_PATH_UNREACHABLE) || path_status==RADAR_PATH_CAPACITY;
            if(retryable && s->path_retries<ZONE2_PATH_DIRECT_RETRIES) {
                s->path_retries++;
                return s->phase=ZONE2_SCHEDULE_REQUEST;
            }
            return fail(s,ZONE2_NAV_STATUS);
        }
        if(!reply.status.path_valid)return fail(s,ZONE2_NAV_STATUS);
        if(!Zone2NavPath_ContextMatches(&s->map.context,&reply.identity))return fail(s,ZONE2_NAV_IDENTITY);
        s->path=reply.path;
#endif
#if APP_ZONE2_POSE_TRACE_ENABLE
        trace_reply(s->leg==0U && s->qr_prefetch?1U:s->leg,&s->path,
            (uint8_t)(s->leg==0U && s->qr_prefetch?2U:s->leg+1U),now_ms);
#endif
        s->phase=ZONE2_SCHEDULE_POSE;
    }
#else
    if(!Zone2NavPath_Leg(s->start_id,s->leg,&leg)) return fail(s,ZONE2_NAV_INPUT);
#endif
    if(!fresh_pose(s,pose,now_ms)) return s->phase;
#if APP_ZONE2_RADAR_NAV_ENABLE
    if(s->leg==0U && s->start_id==2U)leg.start_heading_deg=0.0f;
#endif
#if APP_ZONE2_RADAR_NAV_ENABLE && APP_ZONE2_MISSION_ENABLE
    if(s->leg<2U)
#endif
        if(!(fabsf(remainderf(pose->heading_deg-leg.start_heading_deg,360.0f))<=2.0f)) return s->phase;
    s->geometry.actual=pose->position;
#if APP_ZONE2_RADAR_NAV_ENABLE
    if(s->leg==0U && !s->qr_prefetch) {
        s->qr_approach=s->path;
        s->qr_prefetch=1U;
        s->path_retries=0U;
        s->phase=ZONE2_SCHEDULE_REQUEST;
        return s->phase;
    }
    if(!s->qr_returning)
#endif
        if(!Zone2NavPath_Station(leg.goal,&s->geometry.terminal)) return fail(s,ZONE2_NAV_TERMINAL);
    /* Use the same raw stop for both visits, including QR retry. */
    if(leg.start==2U && leg.goal==14U)s->geometry.terminal.x_mm=FIELD_RAW_X_MM;
    /* Plan the nominal turn and swept envelope from the stage heading.
     * Keep the measured position and check its heading against that envelope. */
    s->geometry.config.start_heading_deg=leg.start_heading_deg;
    s->geometry.config.goal_heading_deg=leg.goal_heading_deg;
#if APP_ZONE2_RADAR_NAV_ENABLE
    /* A completed retry is already at the scan point. Start the A* departure
     * from its measured pose instead of planning another scanner approach. */
    if(s->leg<=1U && !s->qr_retried)
        result=Zone2NavPath_PrepareQr(&s->map,s->leg==0U,&s->qr_approach,&s->path,
            &s->geometry,&s->route,&s->plan);
    else result=Zone2NavPath_PrepareGridLeg(&s->map,&leg,path_id,&s->path,&s->geometry,&s->route,&s->plan);
#else
    result=Zone2NavPath_PrepareLocal(&s->map,s->leg,&s->geometry,&s->route,&s->plan);
#endif
    if(result!=ZONE2_NAV_OK) return fail(s,result);
    if(!Zone2NavSchedule_MapCurrent(s)) return fail(s,ZONE2_NAV_STALE_MAP);
#if APP_ZONE2_RADAR_NAV_ENABLE
    if(s->qr_returning)s->route.completed_legs=0U;
#elif APP_ZONE2_POSE_TRACE_ENABLE
    trace_local(s->leg,&leg,s->route.reference.count,now_ms);
#endif
    s->prepared_sample_ms=pose->sample_ms;s->phase=ZONE2_SCHEDULE_READY;
    return s->phase;
}

bool Zone2NavSchedule_BeginLeg(Zone2NavSchedule *s,const FusionIdentity *identity,uint32_t session,uint32_t now_ms)
{
    if(s->phase!=ZONE2_SCHEDULE_READY || !session || session==s->session ||
       !same_identity(identity,&s->plan.input.identity) ||
       (uint32_t)(now_ms-s->prepared_sample_ms)>s->geometry.config.max_age_ms) return false;
    if(!Zone2NavSchedule_MapCurrent(s)) {
        fail(s,ZONE2_NAV_STALE_MAP);
        return false;
    }
    s->session=session;s->phase=ZONE2_SCHEDULE_ACTIVE;
#if APP_ZONE2_POSE_TRACE_ENABLE
    if(g_zone2_route_trace.state==ZONE2_ROUTE_TRACE_CAPTURE) {
        volatile Zone2RouteTraceLeg *record=&g_zone2_route_trace.legs[s->leg];
        record->begin_elapsed_ms=now_ms-g_zone2_route_trace.run_start_ms;
        record->session=session;
        record->flags|=ZONE2_ROUTE_TRACE_BEGUN;
    }
#endif
    return true;
}

bool Zone2NavSchedule_Arrive(Zone2NavSchedule *s,uint32_t session,bool station_arrived,
    const FusionObservation *pose,uint32_t now_ms)
{
    if(s->phase!=ZONE2_SCHEDULE_ACTIVE) return false;
    if(!Zone2NavSchedule_MapCurrent(s)) {
        fail(s,ZONE2_NAV_STALE_MAP);
        return false;
    }
    if(session!=s->session || !station_arrived || !fresh_pose(s,pose,now_ms) || pose->stopped!=1U ||
       !same_identity(&pose->identity,&s->plan.input.identity)) return false;
    /* Competition return completes on a verified stop; app_zone2 reports containment separately. */
    if(!ZONE2_DIRECT_RETURN && s->leg+1U==ZONE2_NAV_LEGS &&
       !Zone2NavPath_InsideReturn(s->start_id,pose->position,pose->heading_deg,s->geometry.config.position_budget_mm,
           s->geometry.config.heading_budget_deg,pose->stopped)) return false;
#if APP_ZONE2_POSE_TRACE_ENABLE
    if(g_zone2_route_trace.state==ZONE2_ROUTE_TRACE_CAPTURE) {
        volatile Zone2RouteTraceLeg *record=&g_zone2_route_trace.legs[s->leg];
        record->arrive_elapsed_ms=now_ms-g_zone2_route_trace.run_start_ms;
        record->stop_source_ms=pose->sample_ms;
        record->flags|=ZONE2_ROUTE_TRACE_ARRIVED;
    }
#endif
    s->plan.valid=0U;
#if APP_ZONE2_RADAR_NAV_ENABLE
    s->qr_returning=0U;
    s->path_retries=0U;
    s->leg+=s->route.completed_legs;
    s->phase=s->leg==ZONE2_NAV_LEGS?ZONE2_SCHEDULE_DONE:ZONE2_SCHEDULE_REQUEST;
#else
    s->phase=++s->leg==ZONE2_NAV_LEGS?ZONE2_SCHEDULE_DONE:ZONE2_SCHEDULE_POSE;
#endif
    return true;
}

#if APP_ZONE2_RADAR_NAV_ENABLE
bool Zone2NavSchedule_RetryQr(Zone2NavSchedule *s,uint32_t session,const FusionObservation *pose,uint32_t now_ms)
{
    if(!s || s->phase!=ZONE2_SCHEDULE_REQUEST || s->leg!=2U ||
       s->qr_retried || s->session!=session ||
       !fresh_pose(s,pose,now_ms) || pose->stopped!=1U ||
       !same_identity(&pose->identity,&s->plan.input.identity)) return false;
    if(!Zone2NavSchedule_MapCurrent(s)) {
        fail(s,ZONE2_NAV_STALE_MAP);
        return false;
    }
    if(!s->route.qr_edge || s->route.qr_edge>=s->route.reference.count) return false;
    /* Save before planning overwrites the first leg, including pose re-preparation. */
    s->geometry.terminal=s->route.reference.points[s->route.qr_edge];
    s->qr_retried=1U;s->qr_returning=1U;s->leg=1U;
    return true;
}
#endif

void Zone2NavSchedule_Abort(Zone2NavSchedule *s)
{
    if(s->phase>ZONE2_SCHEDULE_IDLE && s->phase<ZONE2_SCHEDULE_DONE) (void)fail(s,ZONE2_NAV_STATUS);
}
