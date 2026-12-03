#include "zone2_nav_path.h"
#include "field_map.h"
#if APP_ZONE2_RADAR_NAV_ENABLE
#include "radar_zone_config.h"
#endif
#include "zone2_fixed_routes_20261121.h"
#include <math.h>
#include <string.h>
#define ZONE2_START_AREA_MM 300.0f
#define ZONE2_NAV_PI 3.14159265358979323846f
#if APP_ZONE2_RADAR_NAV_ENABLE
#define ZONE2_GRID_CELLS 25U
#define ZONE2_GRID_COLUMNS 5U
#define ZONE2_GRID_MASK ((1UL<<ZONE2_GRID_CELLS)-1UL)
#endif

uint32_t Zone2NavPath_Leg(uint8_t start_id,uint32_t index,Zone2NavLeg *leg)
{
    static const Zone2NavLeg legs[ZONE2_NAV_LEGS]={
        {0,2,90,90},{2,14,90,90},{14,10,90,-90},{10,22,-90,180},
        {22,14,180,90},{14,10,90,-90},{10,22,-90,180},{22,0,180,90}
    };
    if(!leg || index>=ZONE2_NAV_LEGS || (start_id!=1U && start_id!=2U)) return 0U;
    *leg=legs[index];
    if(start_id==1U) {
        if(index==0U) leg->start=4U;
        if(index+1U==ZONE2_NAV_LEGS) leg->goal=4U;
    }
#if APP_ZONE2_RADAR_NAV_ENABLE
    if(start_id==2U && index==0U) leg->start_heading_deg=0.0f;
#endif
    return 1U;
}
uint32_t Zone2NavPath_Station(uint8_t id,FusionPoint *point)
{
    FieldPoint p;
    if(!point) return 0U;
    if(id==2U) p=(FieldPoint){FIELD_SCAN_X_MM,FIELD_SCAN_Y_MM};
    else if((id!=0U && id!=4U && id!=10U && id!=14U && id!=22U) ||
       !FieldMap_Park(id,&p)) return 0U;
    *point=(FusionPoint){p.x_mm,p.y_mm};
    return 1U;
}
static uint32_t append(FusionInput *in,FusionPoint point)
{
    if(in->count && hypotf(point.x_mm-in->points[in->count-1U].x_mm,
        point.y_mm-in->points[in->count-1U].y_mm)<0.01f) return 1U;
    if(in->count>=FUSION_POINTS) return 0U;
    in->points[in->count++]=point;
    return 1U;
}
static float wrap(float heading)
{
    float angle=fmodf(heading+180.0f,360.0f);
    if(angle<0.0f) angle+=360.0f;
    return angle-180.0f;
}
static void prepare_turns(Zone2NavRoute *route,const FusionPlan *plan)
{
    const FusionConfig *config=&route->reference.config;
    route->preferred.travel_heading_deg=plan->hold_heading_deg;
    if(plan->heading_node2) {
        route->preferred.first_deg=route->preferred.second_deg=90*plan->turn_direction;
    } else if(plan->turn_direction==-1) {
        route->preferred.first_deg=route->preferred.second_deg=-90;
        route->alternate=(Zone2NavTurns){wrap(plan->hold_heading_deg+180.0f),90,90};
        route->has_alternate=1U;
    } else route->preferred.first_deg=(int32_t)roundf(wrap(config->goal_heading_deg-config->start_heading_deg));
}

#if APP_ZONE2_RADAR_NAV_ENABLE
uint32_t Zone2NavPath_GridCenter(uint8_t id,FusionPoint *point)
{
    FieldPoint center;
    if(!point || !FieldMap_CellCenter(id,&center)) return 0U;
    *point=(FusionPoint){center.x_mm,center.y_mm};
    return 1U;
}

uint32_t Zone2NavPath_ContextMatches(const Zone2NavContext *a,const Zone2NavContext *b)
{
    return a->run_id==b->run_id && a->map_generation==b->map_generation &&
        a->layout_id==b->layout_id && a->link_generation==b->link_generation &&
        a->scan_sequence==b->scan_sequence && a->start_id==b->start_id &&
        a->node_id==b->node_id && a->zone==b->zone;
}

static uint32_t cell_of(FusionPoint point)
{
    uint32_t row,col;
    if(!(point.x_mm>=0.0f && point.x_mm<FIELD_SIZE_MM &&
         point.y_mm>=0.0f && point.y_mm<FIELD_SIZE_MM)) return ZONE2_GRID_CELLS;
    row=(uint32_t)(point.y_mm/FIELD_GRID_SIZE_MM);
    col=(uint32_t)(point.x_mm/FIELD_GRID_SIZE_MM);
    if(row&1U) col=ZONE2_GRID_COLUMNS-1U-col;
    return row*ZONE2_GRID_COLUMNS+col;
}

static Zone2NavPathResult check_span(FieldPoint from,FieldPoint to,uint32_t occupied,uint32_t *visited)
{
    float dx=to.x_mm-from.x_mm,dy=to.y_mm-from.y_mm;
    FusionPoint point={from.x_mm,from.y_mm};
    if(dx!=0.0f && dy!=0.0f) return ZONE2_NAV_NON_AXIS;
    if(dx==0.0f && dy==0.0f) return ZONE2_NAV_REPEAT;
    dx=dx==0.0f?0.0f:copysignf(FIELD_GRID_SIZE_MM,dx);
    dy=dy==0.0f?0.0f:copysignf(FIELD_GRID_SIZE_MM,dy);
    while(point.x_mm!=to.x_mm || point.y_mm!=to.y_mm) {
        uint32_t id,bit;
        point.x_mm+=dx;point.y_mm+=dy;
        id=cell_of(point);
        if(id>=ZONE2_GRID_CELLS) return ZONE2_NAV_FORMAT;
        bit=1UL<<id;
        if(*visited&bit) return ZONE2_NAV_REPEAT;
        if(occupied&bit) return ZONE2_NAV_OCCUPIED;
        *visited|=bit;
    }
    return ZONE2_NAV_OK;
}

static uint32_t projects_inside_span(FusionPoint point,FieldPoint from,FieldPoint to)
{
    if(from.x_mm==to.x_mm) return (point.y_mm-from.y_mm)*(point.y_mm-to.y_mm)<0.0f;
    return (point.x_mm-from.x_mm)*(point.x_mm-to.x_mm)<0.0f;
}

static Zone2NavPathResult convert_radar(const Zone2NavMap *map,const radar_client_path_result_t *path,
    const Zone2NavGeometry *g,Zone2NavRoute *route)
{
    FusionInput *in=&route->reference;
    FieldPoint center,next;
    FusionPoint start=route->entry_needed?route->entry_to:g->actual;
    uint32_t i;
    if(path->start>=ZONE2_GRID_CELLS || path->goal>=ZONE2_GRID_CELLS ||
       path->waypoint_count>RADAR_CLIENT_MAX_WAYPOINTS) return ZONE2_NAV_FORMAT;
    if(!path->waypoint_count || path->waypoints[path->waypoint_count-1U]!=path->goal)
        return ZONE2_NAV_TERMINAL;
    if(cell_of(g->actual)!=path->start || cell_of(g->terminal)!=path->goal) return ZONE2_NAV_POSE_CELL;
    route->visited_mask=1UL<<path->start;
    if(map->occupied_mask&route->visited_mask) return ZONE2_NAV_OCCUPIED;
    if(!FieldMap_CellCenter(path->start,&center) || !FieldMap_CellCenter(path->waypoints[0],&next))
        return ZONE2_NAV_FORMAT;
    if(!append(in,start)) return ZONE2_NAV_CAPACITY;
    if(!projects_inside_span(start,center,next) && !append(in,(FusionPoint){center.x_mm,center.y_mm}))
        return ZONE2_NAV_CAPACITY;
    for(i=0U;i<path->waypoint_count;i++) {
        const uint32_t id=path->waypoints[i];
        Zone2NavPathResult result;
        if(!FieldMap_CellCenter(id,&next)) return ZONE2_NAV_FORMAT;
        result=check_span(center,next,map->occupied_mask,&route->visited_mask);
        if(result!=ZONE2_NAV_OK) return result;
        if(!(path->start==2U && path->goal==14U && g->actual.y_mm==ZONE2_QR_Y_MM) &&
           i+1U==path->waypoint_count && projects_inside_span(g->terminal,center,next) &&
           !(path->goal==2U &&
             (g->terminal.y_mm==ZONE2_QR_Y_MM || g->terminal.y_mm==FIELD_SCAN_Y_MM) && center.y_mm==next.y_mm)) break;
        if(!append(in,(FusionPoint){next.x_mm,next.y_mm})) return ZONE2_NAV_CAPACITY;
        if(i+1U<path->waypoint_count) {
            FieldPoint following;
            if(!FieldMap_CellCenter(path->waypoints[i+1U],&following))return ZONE2_NAV_FORMAT;
            if((next.x_mm-center.x_mm)*(following.y_mm-next.y_mm)!=
               (next.y_mm-center.y_mm)*(following.x_mm-next.x_mm))
                route->corner_mask|=1UL<<(in->count-1U);
        }
        center=next;
    }
    if(!append(in,g->terminal)) return ZONE2_NAV_CAPACITY;
    return in->count<2U?ZONE2_NAV_COINCIDENT:ZONE2_NAV_OK;
}

static uint32_t add_radar_boxes(uint32_t occupied,FusionInput *in)
{
    uint32_t id;
    /* The two white station zones reserve the full 580-by-150 mm footprint. */
    in->boxes[in->box_count++]=(FusionBox){0.0f,910.0f,150.0f,1490.0f};
    in->boxes[in->box_count++]=(FusionBox){910.0f,2250.0f,1490.0f,2400.0f};
    for(id=0U;id<ZONE2_GRID_CELLS;id++) {
        if(occupied&(1UL<<id)) {
            const float half=FIELD_GRID_SIZE_MM*0.5f;
            FieldPoint point;
            if(in->box_count>=FUSION_BOXES || !FieldMap_CellCenter(id,&point)) return 0U;
            in->boxes[in->box_count++]=(FusionBox){point.x_mm-half,point.y_mm-half,
                point.x_mm+half,point.y_mm+half};
        }
    }
    return 1U;
}

static uint32_t entry_clear(Zone2NavRoute *route,FusionPlan *plan)
{
    FusionInput *in=&route->reference;
    const uint32_t count=in->count;
    const FusionPoint next=in->points[1];
    const float goal_heading=in->config.goal_heading_deg;
    uint32_t valid;
    in->count=2U;
    in->points[0]=route->entry_from;
    in->points[1]=route->entry_to;
    in->config.goal_heading_deg=in->config.start_heading_deg;
    valid=FusionReference_Prepare(plan,in,0);
    in->config.goal_heading_deg=goal_heading;
    in->points[0]=route->entry_to;
    in->points[1]=next;
    in->count=count;
    plan->valid=0U;
    return valid;
}

static uint32_t prepare_radar_split(const Zone2NavRoute *route,FusionPlan *plan)
{
    const FusionInput *in=&route->reference;
    uint32_t first,second;
    for(first=1U;first+2U<in->count;first++) {
        if(!(route->corner_mask&(1UL<<first))) continue;
        for(second=first+1U;second+1U<in->count;second++) {
            if((route->corner_mask&(1UL<<second)) &&
               (FusionReference_PrepareSplitHeading(plan,in,first,second,-1,0) ||
                FusionReference_PrepareSplitHeading(plan,in,first,second,1,0))) return 1U;
        }
    }
    for(second=1U;second+1U<in->count;second++) {
        if((route->corner_mask&(1UL<<second)) &&
           (FusionReference_PrepareSplitHeading(plan,in,0U,second,-1,0) ||
            FusionReference_PrepareSplitHeading(plan,in,0U,second,1,0))) return 1U;
    }
    return 0U;
}

static Zone2NavPathResult prepare_radar_geometry(const Zone2NavMap *map,const Zone2NavLeg *leg,
    uint32_t path_id,const RadarObserverPathReply *reply,const Zone2NavGeometry *g,
    Zone2NavRoute *route,FusionPlan *plan,const FusionPoint *entry,uint32_t perimeter)
{
    FusionInput *in=&route->reference;
    FusionCheck check;
    Zone2NavPathResult result;
    uint32_t i;
    memset(route,0,sizeof(*route));
    if(entry) {
        if(cell_of(*entry)!=leg->start) return ZONE2_NAV_POSE_CELL;
        route->entry_to=*entry;
        route->entry_from=g->actual;
        route->entry_needed=hypotf(g->actual.x_mm-entry->x_mm,g->actual.y_mm-entry->y_mm)>=0.01f;
    }
    result=convert_radar(map,&reply->path,g,route);
    if(result!=ZONE2_NAV_OK) return result;
    if(perimeter) {
        /* Move the wire waypoints inside their original cells onto the gray lane
         * between the white work area and the yellow zone. Leave both poses intact. */
        for(i=1U;i+1U<in->count;i++) {
            if(in->points[i].x_mm==0.5f*FIELD_GRID_SIZE_MM)
                in->points[i].x_mm=350.0f;
            if(in->points[i].y_mm==FIELD_SIZE_MM-0.5f*FIELD_GRID_SIZE_MM)
                in->points[i].y_mm=2050.0f;
        }
    }
    route->completed_legs=1U;
    in->identity=(FusionIdentity){map->context.run_id,map->context.start_id,map->context.map_generation,
        map->context.layout_id,path_id,leg->start>leg->goal?1U:0U};
    in->model_only=1U;
    in->config=g->config;
    in->config.body_length_mm=VEHICLE_BODY_LENGTH_MM;
    in->config.body_width_mm=VEHICLE_BODY_WIDTH_MM;
    in->config.geometry=g_chassis_geometry;
    for(i=0U;i+1U<in->count;i++) in->speed_mm_s[i]=g->speed_mm_s;
    if(!add_radar_boxes(map->occupied_mask,in)) return ZONE2_NAV_CAPACITY;
    if(route->entry_needed && !entry_clear(route,plan)) return ZONE2_NAV_GEOMETRY;
    if(!FusionReference_Prepare(plan,in,&check)) {
        if(check.reason!=FUSION_GEOMETRY) return ZONE2_NAV_INPUT;
        if(fabsf(fabsf(wrap(in->config.goal_heading_deg-in->config.start_heading_deg))-180.0f)<0.001f) {
            if(!prepare_radar_split(route,plan)) return ZONE2_NAV_GEOMETRY;
        } else {
            for(i=1U;i+1U<in->count;i++) {
                if((route->corner_mask&(1UL<<i)) &&
                   FusionReference_PrepareHeadingAtNode(plan,in,i,&check)) break;
            }
            if(!plan->valid) return ZONE2_NAV_GEOMETRY;
        }
    }
    prepare_turns(route,plan);
    return ZONE2_NAV_OK;
}

Zone2NavPathResult Zone2NavPath_PrepareRadarLeg(const Zone2NavMap *map,const Zone2NavLeg *leg,
    uint32_t path_id,const RadarObserverPathReply *reply,const Zone2NavGeometry *g,
    Zone2NavRoute *route,FusionPlan *plan)
{
    Zone2NavPathResult result;
    FusionPoint entry;
    if(plan) plan->valid=0U;
    if(!map || !leg || !path_id || !reply || !g || !route || !plan ||
       !(g->speed_mm_s>0.0f && g->speed_mm_s<=2000.0f)) return ZONE2_NAV_INPUT;
    if(map->valid!=1U || (map->occupied_mask&~ZONE2_GRID_MASK) ||
       !map->context.run_id || !map->context.layout_id || !map->context.map_generation ||
       !map->context.link_generation || (map->context.start_id!=1U && map->context.start_id!=2U) ||
       map->context.zone!=map->context.start_id ||
       map->context.node_id!=RADAR_COMPETITION_NODE_ID) return ZONE2_NAV_STALE_MAP;
    if(!Zone2NavPath_ContextMatches(&map->context,&reply->identity) ||
       reply->path.start!=leg->start || reply->path.goal!=leg->goal) return ZONE2_NAV_IDENTITY;
    if(!reply->status.path_valid || reply->status.stage<5U || reply->status.stage>8U ||
       reply->status.error || reply->path.status) return ZONE2_NAV_STATUS;
    if(path_id==1U && (map->context.start_id==2U || (g->terminal.y_mm==ZONE2_QR_Y_MM || g->terminal.y_mm==FIELD_SCAN_Y_MM))) {
        if(!Zone2NavPath_GridCenter(leg->start,&entry)) return ZONE2_NAV_FORMAT;
        result=prepare_radar_geometry(map,leg,path_id,reply,g,route,plan,&entry,0U);
        if(result==ZONE2_NAV_GEOMETRY && route->corner_mask)
            return prepare_radar_geometry(map,leg,path_id,reply,g,route,plan,&entry,1U);
        return result;
    }
    result=prepare_radar_geometry(map,leg,path_id,reply,g,route,plan,0,0U);
    if(result!=ZONE2_NAV_GEOMETRY) return result;
    if(route->corner_mask && ((leg->start==14U && leg->goal==10U) ||
       (leg->start==2U && leg->goal==14U)))
        return prepare_radar_geometry(map,leg,path_id,reply,g,route,plan,0,1U);
    /* Keep the station heading while translating inside the radar start cell. */
    if(leg->start==10U) {
        if(!Zone2NavPath_Station(leg->start,&entry)) return ZONE2_NAV_TERMINAL;
    } else if(leg->start==22U) {
        entry=(FusionPoint){1200.0f,2000.0f};
    } else return result;
    return prepare_radar_geometry(map,leg,path_id,reply,g,route,plan,&entry,0U);
}

/* Scratch is owned by the navigation task, just like the active route. */
static Zone2NavRoute qr_departure;
static FusionPlan qr_departure_plan;
Zone2NavPathResult Zone2NavPath_PrepareQr(const Zone2NavMap *map,uint32_t startup,
    const RadarObserverPathReply *approach,const RadarObserverPathReply *departure,
    const Zone2NavGeometry *geometry,Zone2NavRoute *route,FusionPlan *plan)
{
    const uint32_t blocked=map->occupied_mask&(1UL<<ZONE2_QR_BLOCKED_CELL);
    const FusionPoint scan={FIELD_SCAN_X_MM,blocked?FIELD_SCAN_Y_MM:ZONE2_QR_Y_MM};
    const Zone2NavLeg outbound={2U,14U,90.0f,90.0f};
    Zone2NavGeometry g=*geometry;
    Zone2NavLeg inbound;
    Zone2NavPathResult result;
    FusionInput *in=&route->reference;
    FusionPoint first,last,before,after;
    uint32_t i,join,attempt,inbound_count,inbound_corners;
    if(startup) {
        if(!Zone2NavPath_Leg(map->context.start_id,0U,&inbound))return ZONE2_NAV_INPUT;
        g.terminal=scan;
        g.config.goal_heading_deg=90.0f;
        g.config.start_heading_deg=inbound.start_heading_deg;
        result=Zone2NavPath_PrepareRadarLeg(map,&inbound,1U,approach,&g,route,plan);
        if(result!=ZONE2_NAV_OK)return result;
    }
    g.actual=scan;g.terminal=geometry->terminal;
    g.config.start_heading_deg=g.config.goal_heading_deg=90.0f;
    result=Zone2NavPath_PrepareRadarLeg(map,&outbound,2U,departure,&g,&qr_departure,&qr_departure_plan);
    if(result!=ZONE2_NAV_OK)return result;
    if(!startup) {
        FusionPoint center;
        if(!Zone2NavPath_GridCenter(2U,&center) ||
           hypotf(geometry->actual.x_mm-center.x_mm,geometry->actual.y_mm-center.y_mm)>
                geometry->config.position_tolerance_mm)return ZONE2_NAV_GEOMETRY;
        *route=qr_departure;
        route->reference.count=0U;
        if(!append(&route->reference,geometry->actual) || !append(&route->reference,scan))
            return ZONE2_NAV_CAPACITY;
        route->corner_mask=0U;
        route->entry_needed=0U;
    }
    if(!Zone2NavPath_GridCenter(departure->path.waypoints[0],&first))
        return ZONE2_NAV_FORMAT;
    inbound_count=in->count;
    inbound_corners=route->corner_mask;
    last=in->points[inbound_count-2U];
    for(attempt=0U;attempt<2U;attempt++) {
        uint32_t departure_index=1U;
        join=in->count-1U;
        if(!attempt && first.x_mm!=scan.x_mm) {
            if(startup) {
                FusionPoint arrival;
                const uint32_t count=approach->path.waypoint_count;
                const uint8_t previous=count>1U?approach->path.waypoints[count-2U]:approach->path.start;
                if(!Zone2NavPath_GridCenter(previous,&arrival))return ZONE2_NAV_FORMAT;
                if(arrival.x_mm!=scan.x_mm) {
                    /* Stay on the arrival side selected by radar, including a U-turn. */
                    in->count--;
                    if(last.x_mm==scan.x_mm && last.y_mm==0.5f*FIELD_GRID_SIZE_MM)in->count--;
                    if(!append(in,(FusionPoint){scan.x_mm+copysignf(160.0f,arrival.x_mm-scan.x_mm),scan.y_mm}) ||
                       !append(in,scan)) return ZONE2_NAV_CAPACITY;
                    join=in->count-1U;
                }
            }
            if(!append(in,(FusionPoint){scan.x_mm+copysignf(160.0f,first.x_mm-scan.x_mm),scan.y_mm}))
                return ZONE2_NAV_CAPACITY;
            /* Replace the QR cell center by the exit point on the scan line. */
            departure_index=2U;
        }
        for(i=departure_index;i<qr_departure.reference.count;i++) {
            const uint32_t node=in->count;
            if(!append(in,qr_departure.reference.points[i]))return ZONE2_NAV_CAPACITY;
            if(in->count==node)continue;
            if(qr_departure.corner_mask&(1UL<<i))route->corner_mask|=1UL<<node;
            in->speed_mm_s[node-1U]=g.speed_mm_s;
        }
        in->speed_mm_s[join-1U]=ZONE2_QR_SPEED_MM_S;
        in->speed_mm_s[join]=ZONE2_QR_SPEED_MM_S;
        if(FusionReference_Prepare(plan,in,0))break;
        if(attempt || departure_index==1U)return ZONE2_NAV_GEOMETRY;
        /* If the lateral splice is blocked, retain the checked radar centerlines. */
        in->count=inbound_count;
        in->points[inbound_count-2U]=last;
        in->points[inbound_count-1U]=scan;
        in->speed_mm_s[inbound_count-2U]=g.speed_mm_s;
        route->corner_mask=inbound_corners;
    }
    route->visited_mask|=qr_departure.visited_mask;
    before=in->points[join-1U];
    after=in->points[join+1U];
    route->qr_stop=attempt || (scan.x_mm-before.x_mm)*(after.x_mm-scan.x_mm)+
                              (scan.y_mm-before.y_mm)*(after.y_mm-scan.y_mm)<=0.0f ||
                   (scan.x_mm-before.x_mm)*(after.y_mm-scan.y_mm)!=
                   (scan.y_mm-before.y_mm)*(after.x_mm-scan.x_mm);
    route->qr_edge=(uint8_t)join;
    route->completed_legs=startup?2U:1U;
    return ZONE2_NAV_OK;
}

Zone2NavPathResult Zone2NavPath_PrepareRadar(const Zone2NavMap *map,uint32_t index,
    const RadarObserverPathReply *reply,const Zone2NavGeometry *g,Zone2NavRoute *route,FusionPlan *plan)
{
    Zone2NavLeg leg;
    if(plan) plan->valid=0U;
    if(!map || !Zone2NavPath_Leg(map->context.start_id,index,&leg)) return ZONE2_NAV_INPUT;
    return Zone2NavPath_PrepareRadarLeg(map,&leg,index+1U,reply,g,route,plan);
}
#endif

static Zone2NavPathResult prepare_local(const Zone2NavMap *map,uint32_t index,
    const Zone2NavGeometry *g,Zone2NavRoute *route,FusionPlan *plan,uint32_t force_return)
{
    Zone2NavLeg leg;
    FusionInput *in;
    FusionCheck check;
    FusionPoint return_park;
    uint32_t i;
    const Zone2FixedRoute *fixed;
    if(plan) plan->valid=0U;
    if(!map || !route || !plan || !g || map->valid!=1U || !map->context.run_id ||
       !map->context.layout_id || !map->context.map_generation ||
       !Zone2NavPath_Leg(map->context.start_id,index,&leg) ||
       !(g->speed_mm_s>0.0f && g->speed_mm_s<=2000.0f) ||
       (force_return && index!=2U && index!=5U)) return ZONE2_NAV_INPUT;
    memset(route,0,sizeof(*route));
    route->completed_legs=1U;
    in=&route->reference;
    in->identity=(FusionIdentity){map->context.run_id,map->context.start_id,map->context.map_generation,
        map->context.layout_id,index+1U,leg.start>leg.goal?1U:0U};
    in->model_only=1U;
    in->config=g->config;
    in->config.body_length_mm=VEHICLE_BODY_LENGTH_MM;
    in->config.body_width_mm=VEHICLE_BODY_WIDTH_MM;
    in->config.geometry=g_chassis_geometry;
    fixed=&s_zone2_fixed_routes[map->context.start_id-1U][index];
    if(fixed->count<2U || fixed->count>3U) return ZONE2_NAV_FORMAT;
    if(leg.start==10U && g->actual.x_mm>336.5f+0.01f) {
        route->entry_needed=1U;route->entry_from=g->actual;
        route->entry_to=(FusionPoint){336.5f,g->actual.y_mm};
        if(!append(in,route->entry_to))return ZONE2_NAV_CAPACITY;
    } else if(!append(in,g->actual)) return ZONE2_NAV_CAPACITY;
    /* Try the true measured pose directly first. Only geometric refusal of
     * this valid raw candidate may select the configured-return fallback. */
    if(!force_return && (index==2U || index==5U)) {
        if(!append(in,g->terminal)) return ZONE2_NAV_CAPACITY;
        if(in->count<2U) return ZONE2_NAV_COINCIDENT;
        in->speed_mm_s[0]=g->speed_mm_s;
        if(FusionReference_Prepare(plan,in,&check)) {
            route->raw_direct=1U;
            goto prepared;
        }
        if(check.reason!=FUSION_GEOMETRY) return ZONE2_NAV_INPUT;
        in->count=1U;
    }
    /* The fallback returns to named parking, then follows its safe suffix.
     * An already-arrived pose keeps its actual coordinates; never rebase it. */
    if(index==2U || index==5U) {
        if(!Zone2NavPath_Station(leg.start,&return_park)) return ZONE2_NAV_TERMINAL;
        if(!(g->config.position_tolerance_mm>=0.0f &&
             g->config.position_tolerance_mm<=g->config.position_budget_mm)) return ZONE2_NAV_INPUT;
        if(hypotf(g->actual.x_mm-return_park.x_mm,g->actual.y_mm-return_park.y_mm)>
             g->config.position_tolerance_mm) {
            if(!append(in,return_park)) return ZONE2_NAV_CAPACITY;
            route->return_stop_node=1U;
        }
    }
    for(i=1U;i+1U<fixed->count;i++)
        if(!append(in,fixed->points[i])) return ZONE2_NAV_CAPACITY;
    if(!append(in,g->terminal)) return ZONE2_NAV_CAPACITY;
    if(in->count<2U) return ZONE2_NAV_COINCIDENT;
    for(i=0U;i+1U<in->count;i++) in->speed_mm_s[i]=g->speed_mm_s;
    if(!FusionReference_Prepare(plan,in,&check))
        return check.reason==FUSION_GEOMETRY?ZONE2_NAV_GEOMETRY:ZONE2_NAV_INPUT;
prepared:
    prepare_turns(route,plan);
    return ZONE2_NAV_OK;
}

Zone2NavPathResult Zone2NavPath_PrepareLocal(const Zone2NavMap *map,uint32_t index,
    const Zone2NavGeometry *g,Zone2NavRoute *route,FusionPlan *plan)
{
    return prepare_local(map,index,g,route,plan,0U);
}

Zone2NavPathResult Zone2NavPath_PrepareReturn(const Zone2NavMap *map,uint32_t index,
    const Zone2NavGeometry *g,Zone2NavRoute *route,FusionPlan *plan)
{
#if APP_ZONE2_RADAR_NAV_ENABLE
    if(map && map->context.link_generation) {
        if(plan) plan->valid=0U;
        return ZONE2_NAV_INPUT;
    }
#endif
    return prepare_local(map,index,g,route,plan,1U);
}

uint32_t Zone2NavPath_RawDirectValid(const Zone2NavRoute *route,const FusionPlan *plan)
{
    Zone2NavLeg leg;
    uint32_t path;
    if(!route || !plan || plan->valid!=1U || route->raw_direct!=1U ||
       route->return_stop_node || route->reference.count!=2U || plan->input.count!=2U ||
       memcmp(&route->reference.identity,&plan->input.identity,sizeof(FusionIdentity))) return 0U;
    path=plan->input.identity.path_id;
    return (path==3U || path==6U) &&
        Zone2NavPath_Leg((uint8_t)plan->input.identity.start_id,path-1U,&leg) &&
        leg.start==14U && leg.goal==10U;
}

uint32_t Zone2NavPath_ReturnStopValid(const Zone2NavRoute *route,const FusionPlan *plan)
{
    Zone2NavLeg leg;
    FusionPoint park;
    uint32_t path;
    if(!route || !plan || plan->valid!=1U) return 0U;
    if(route->raw_direct) return Zone2NavPath_RawDirectValid(route,plan);
    if(!route->return_stop_node) return 1U;
    path=plan->input.identity.path_id;
    if(route->return_stop_node!=1U || (path!=3U && path!=6U) || plan->input.count<3U ||
       route->reference.count!=plan->input.count ||
       memcmp(&route->reference.identity,&plan->input.identity,sizeof(FusionIdentity)) ||
       !Zone2NavPath_Leg((uint8_t)plan->input.identity.start_id,path-1U,&leg) ||
       leg.start!=14U || leg.goal!=10U || !Zone2NavPath_Station(leg.start,&park)) return 0U;
    return hypotf(plan->input.points[1].x_mm-park.x_mm,
                  plan->input.points[1].y_mm-park.y_mm)<=0.01f &&
           hypotf(route->reference.points[1].x_mm-park.x_mm,
                  route->reference.points[1].y_mm-park.y_mm)<=0.01f;
}

uint32_t Zone2NavPath_InsideReturn(uint8_t start_id,FusionPoint p,float heading,float pos_error,float heading_error,uint32_t stopped)
{
    float deviation,r,c,s,ex,ey,x;
    if((start_id!=1U && start_id!=2U) || stopped!=1U || !(heading>=-3600.0f && heading<=3600.0f) ||
       !(pos_error>=0.0f && pos_error<=100.0f) || !(heading_error>=0.0f && heading_error<=5.0f)) return 0U;
    deviation=fabsf(wrap(heading-90.0f));
    if(deviation>2.0f) return 0U;
    /* Both support extents increase over this interval (0 to 6 degrees from +Y). */
    r=(deviation+heading_error)*(ZONE2_NAV_PI/180.0f);
    c=cosf(r);s=sinf(r);
    ex=(VEHICLE_BODY_WIDTH_MM*c+VEHICLE_BODY_LENGTH_MM*s)*0.5f+pos_error;
    ey=(VEHICLE_BODY_LENGTH_MM*c+VEHICLE_BODY_WIDTH_MM*s)*0.5f+pos_error;
    x=p.x_mm-(start_id==1U?FIELD_SIZE_MM-ZONE2_START_AREA_MM:0.0f);
    return x>=ex && x<=ZONE2_START_AREA_MM-ex &&
        p.y_mm>=ey && p.y_mm<=ZONE2_START_AREA_MM-ey;
}
