#include "zone2_nav_path.h"
#include "v9.h"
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
#define ZONE2_RAW_LANE_X_MM 2050.0f
#define ZONE2_QR_LONG_EDGE_MM 780.0f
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
    if(index+1U==ZONE2_NAV_LEGS) leg->goal_heading_deg=leg->start_heading_deg;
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

/* The west and north lanes share cells with white station areas. */
static uint32_t radar_waypoint(uint32_t id,FusionPoint *point)
{
    FieldPoint center;
    if(!FieldMap_CellCenter(id,&center)) return 0U;
    *point=(FusionPoint){center.x_mm,center.y_mm};
    if(point->x_mm==0.5f*FIELD_GRID_SIZE_MM) point->x_mm=350.0f;
    /* Keep through traffic inboard of the raw-material turntable. */
    if(point->x_mm==FIELD_SIZE_MM-0.5f*FIELD_GRID_SIZE_MM) point->x_mm=ZONE2_RAW_LANE_X_MM;
    if(point->y_mm==FIELD_SIZE_MM-0.5f*FIELD_GRID_SIZE_MM) point->y_mm=2050.0f;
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

/* Search (cell, incoming direction), following the reference planner's
 * direction-sensitive cost. A grid step outweighs any corner-count tie. */
#define GRID_ASTAR_DIRECTIONS 5U
#define GRID_ASTAR_STATES (ZONE2_GRID_CELLS*GRID_ASTAR_DIRECTIONS)
#define GRID_ASTAR_STEP 32U
#define GRID_YELLOW_MASK ((1UL<<6U)|(1UL<<8U)|(1UL<<16U)|(1UL<<18U))

static uint8_t cell_column(uint8_t cell)
{
    uint8_t col=cell%5U;
    return (cell/5U)&1U?4U-col:col;
}

static uint8_t grid_heuristic(uint8_t cell,uint8_t goal)
{
    int32_t row=(int32_t)(cell/5U)-(int32_t)(goal/5U);
    int32_t col=(int32_t)cell_column(cell)-(int32_t)cell_column(goal);
    return (uint8_t)((row<0?-row:row)+(col<0?-col:col));
}

Zone2NavPathResult Zone2NavPath_Search(uint32_t occupied,uint8_t start,uint8_t goal,
    radar_client_path_result_t *path)
{
    static const int8_t dx[4]={1,0,-1,0},dy[4]={0,1,0,-1};
    uint16_t cost[GRID_ASTAR_STATES];
    uint8_t parent[GRID_ASTAR_STATES],closed[GRID_ASTAR_STATES]={0};
    uint8_t reverse[ZONE2_GRID_CELLS],count=0U;
    uint32_t i,seed,current;
    if(!path)return ZONE2_NAV_INPUT;
    *path=(radar_client_path_result_t){0};
    path->start=start;path->goal=goal;
    if(start>=ZONE2_GRID_CELLS || goal>=ZONE2_GRID_CELLS || (occupied&~ZONE2_GRID_MASK))
        return ZONE2_NAV_INPUT;
    occupied|=GRID_YELLOW_MASK;
    if(occupied&((1UL<<start)|(1UL<<goal)))return ZONE2_NAV_OCCUPIED;
    if(start==goal)return ZONE2_NAV_COINCIDENT;
    for(i=0U;i<GRID_ASTAR_STATES;i++)cost[i]=UINT16_MAX;
    seed=start*GRID_ASTAR_DIRECTIONS+4U;
    cost[seed]=0U;
    for(;;) {
        uint32_t best=UINT16_MAX,dir;
        uint8_t cell;
        current=GRID_ASTAR_STATES;
        for(i=0U;i<GRID_ASTAR_STATES;i++) {
            uint32_t f;
            if(closed[i] || cost[i]==UINT16_MAX)continue;
            f=cost[i]+GRID_ASTAR_STEP*grid_heuristic((uint8_t)(i/GRID_ASTAR_DIRECTIONS),goal);
            if(f<best){best=f;current=i;}
        }
        if(current==GRID_ASTAR_STATES)return ZONE2_NAV_GEOMETRY;
        cell=(uint8_t)(current/GRID_ASTAR_DIRECTIONS);
        if(cell==goal)break;
        closed[current]=1U;
        for(dir=0U;dir<4U;dir++) {
            int32_t col=(int32_t)cell_column(cell)+dx[dir],row=(int32_t)(cell/5U)+dy[dir];
            uint32_t next,state,score;
            if(col<0 || col>=5 || row<0 || row>=5)continue;
            next=(uint32_t)(5*row+((row&1)?4-col:col));
            if(occupied&(1UL<<next))continue;
            state=GRID_ASTAR_DIRECTIONS*next+dir;
            score=cost[current]+GRID_ASTAR_STEP+(current!=seed && current%GRID_ASTAR_DIRECTIONS!=dir);
            if(!closed[state] && score<cost[state]) {
                cost[state]=(uint16_t)score;
                parent[state]=(uint8_t)current;
            }
        }
    }

    while(current!=seed) {
        if(count==ZONE2_GRID_CELLS)return ZONE2_NAV_CAPACITY;
        reverse[count++]=(uint8_t)(current/GRID_ASTAR_DIRECTIONS);
        current=parent[current];
    }
    reverse[count++]=start;
    /* Keep turning points and the goal; the motion builder expects long centerlines. */
    for(i=count-1U;i>1U;i--) {
        if(cell_column(reverse[i])!=cell_column(reverse[i-2U]) &&
           reverse[i]/5U!=reverse[i-2U]/5U)
            path->waypoints[path->waypoint_count++]=reverse[i-1U];
    }
    path->waypoints[path->waypoint_count++]=goal;
    return ZONE2_NAV_OK;
}

static uint32_t projects_inside_span(FusionPoint point,FusionPoint from,FusionPoint to)
{
    if(from.x_mm==to.x_mm) return (point.y_mm-from.y_mm)*(point.y_mm-to.y_mm)<0.0f;
    return (point.x_mm-from.x_mm)*(point.x_mm-to.x_mm)<0.0f;
}

static FusionPoint lower_bend(uint32_t id)
{
    return (FusionPoint){id==0U?300.0f:2050.0f,300.0f};
}

static Zone2NavPathResult convert_radar(const radar_client_path_result_t *path,
    const Zone2NavGeometry *g,Zone2NavRoute *route)
{
    FusionInput *in=&route->reference;
    FusionPoint center,next;
    const FusionPoint start=route->entry_needed?route->entry_to:g->actual;
    const uint32_t qr=(path->goal==2U && (path->start==0U || path->start==4U)) ||
        (path->start==2U && path->goal==14U);
    uint32_t i;
    if(path->start>=ZONE2_GRID_CELLS || path->goal>=ZONE2_GRID_CELLS ||
       path->waypoint_count>RADAR_CLIENT_MAX_WAYPOINTS) return ZONE2_NAV_FORMAT;
    if(!path->waypoint_count || path->waypoints[path->waypoint_count-1U]!=path->goal)
        return ZONE2_NAV_TERMINAL;
    if(cell_of(g->actual)!=path->start || cell_of(g->terminal)!=path->goal) return ZONE2_NAV_POSE_CELL;
    route->visited_mask=1UL<<path->start;
    if(!radar_waypoint(path->start,&center) || !radar_waypoint(path->waypoints[0],&next))
        return ZONE2_NAV_FORMAT;
    if(!append(in,start)) return ZONE2_NAV_CAPACITY;
    if(qr && !route->entry_needed && !projects_inside_span(start,center,next) && !append(in,center))
        return ZONE2_NAV_CAPACITY;
    for(i=0U;i<path->waypoint_count;i++) {
        const uint32_t id=path->waypoints[i];
        FusionPoint point;
        uint32_t corner=0U;
        if(!radar_waypoint(id,&next)) return ZONE2_NAV_FORMAT;
        if(route->visited_mask&(1UL<<id)) return ZONE2_NAV_REPEAT;
        if(center.x_mm!=next.x_mm && center.y_mm!=next.y_mm) return ZONE2_NAV_NON_AXIS;
        route->visited_mask|=1UL<<id;
        if(i+1U==path->waypoint_count) {
            /* Reach the end of the outer lane before turning in to either parking bay. */
            if(!qr && !((id==0U || id==4U) && center.x_mm==next.x_mm)) break;
            if(qr && !(path->start==2U && path->goal==14U && g->actual.y_mm==ZONE2_QR_Y_MM) &&
               projects_inside_span(g->terminal,center,next) &&
               !(path->goal==2U &&
                 (g->terminal.y_mm==ZONE2_QR_Y_MM || g->terminal.y_mm==FIELD_SCAN_Y_MM) &&
                 center.y_mm==next.y_mm)) break;
        }
        if(i+1U<path->waypoint_count) {
            FusionPoint following;
            if(!radar_waypoint(path->waypoints[i+1U],&following))return ZONE2_NAV_FORMAT;
            corner=(next.x_mm-center.x_mm)*(following.y_mm-next.y_mm)!=
                (next.y_mm-center.y_mm)*(following.x_mm-next.x_mm);
        }
        /* Shift the physical bends while retaining the nominal grid axes. */
        point=next;
        if((id==0U || id==4U) &&
           (corner || (i+1U==path->waypoint_count && !qr && center.x_mm==next.x_mm)))
            point=lower_bend(id);
        if(corner && (id==20U || id==24U)) {
            const uint32_t opposite=id==20U?24U:20U;
            point=(FusionPoint){id==20U?300.0f:2100.0f,2100.0f};
            /* Keep clearance from the north white strip between these bends. */
            if(i && path->waypoints[i-1U]==opposite &&
               in->points[in->count-1U].y_mm==point.y_mm &&
               !append(in,(FusionPoint){1200.0f,2070.0f})) return ZONE2_NAV_CAPACITY;
        }
        {
            const FusionPoint previous=in->points[in->count-1U];
            /* Keep clearance from the west white strip between these bends. */
            if(previous.x_mm==300.0f && point.x_mm==300.0f &&
               ((previous.y_mm==300.0f && point.y_mm==2100.0f) ||
                (previous.y_mm==2100.0f && point.y_mm==300.0f)) &&
               !append(in,(FusionPoint){335.0f,1200.0f})) return ZONE2_NAV_CAPACITY;
        }
        if(!append(in,point)) return ZONE2_NAV_CAPACITY;
        if(corner) route->corner_mask|=1UL<<(in->count-1U);
        center=next;
    }
    if(!append(in,g->terminal)) return ZONE2_NAV_CAPACITY;
    return in->count<2U?ZONE2_NAV_COINCIDENT:ZONE2_NAV_OK;
}

static uint32_t add_radar_boxes(uint32_t occupied,FusionInput *in)
{
    uint32_t id;
    /* Keep the fixed white zones first for the radar motion envelope. */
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

static uint32_t prepare_radar_heading(Zone2NavRoute *route,FusionPlan *plan,uint8_t start)
{
    FusionInput *in=&route->reference;
    const float change=fabsf(wrap(in->config.goal_heading_deg-in->config.start_heading_deg));
    uint32_t i,first=0U,second=0U;
    if(change>=89.999f) for(i=1U;i+1U<in->count;i++) {
        if(!(route->corner_mask&(1UL<<i))) continue;
        if(!first) first=i;
        else {second=i;break;}
    }
    if(change>=179.999f) {
        if(!second) {second=first;first=0U;}
    } else {
        second=0U;
        if(!first && change>=89.999f && start==22U && in->points[0].y_mm>2000.0f) {
            /* Leave the white storage strip before an in-place fallback turn. */
            route->entry_from=in->points[0];
            route->entry_to=in->points[0];
            route->entry_to.y_mm=2000.0f;
            route->entry_needed=1U;
            in->points[0]=route->entry_to;
        }
    }
    return FusionReference_PrepareRadar(plan,in,first,second);
}

static Zone2NavPathResult prepare_radar_geometry(const Zone2NavMap *map,const Zone2NavLeg *leg,
    uint32_t path_id,const radar_client_path_result_t *path,const Zone2NavGeometry *g,
    Zone2NavRoute *route,FusionPlan *plan,const FusionPoint *entry)
{
    FusionInput *in=&route->reference;
    Zone2NavPathResult result;
    uint32_t i;
    memset(route,0,sizeof(*route));
    if(entry) {
        FusionPoint next;
        route->entry_to=*entry;
        route->entry_from=g->actual;
        if((path->start==0U || path->start==4U) && path->waypoint_count &&
           radar_waypoint(path->waypoints[0],&next) &&
           (entry->x_mm-g->actual.x_mm)*(next.y_mm-entry->y_mm)!=
           (entry->y_mm-g->actual.y_mm)*(next.x_mm-entry->x_mm))
            route->entry_to=lower_bend(path->start);
        route->entry_needed=hypotf(g->actual.x_mm-route->entry_to.x_mm,
            g->actual.y_mm-route->entry_to.y_mm)>=0.01f;
    }
    result=convert_radar(path,g,route);
    if(result!=ZONE2_NAV_OK) return result;
    route->completed_legs=1U;
    in->identity=(FusionIdentity){map->context.run_id,map->context.start_id,map->context.map_generation,
        map->context.layout_id,path_id,leg->start>leg->goal?1U:0U};
    in->model_only=1U;
    in->config=g->config;
    in->config.body_length_mm=VEHICLE_BODY_LENGTH_MM;
    in->config.body_width_mm=VEHICLE_BODY_WIDTH_MM;
    in->config.geometry=g_chassis_geometry;
    for(i=0U;i+1U<in->count;i++) in->speed_mm_s[i]=g->speed_mm_s;
    /* The boxes are still available to station services and final parking recovery. */
    if(!add_radar_boxes(map->occupied_mask,in)) return ZONE2_NAV_CAPACITY;
    if(!prepare_radar_heading(route,plan,leg->start)) return ZONE2_NAV_INPUT;
    prepare_turns(route,plan);
    return ZONE2_NAV_OK;
}

Zone2NavPathResult Zone2NavPath_PrepareGridLeg(const Zone2NavMap *map,const Zone2NavLeg *leg,
    uint32_t path_id,const radar_client_path_result_t *path,const Zone2NavGeometry *g,
    Zone2NavRoute *route,FusionPlan *plan)
{
    FusionPoint entry;
    if(plan) plan->valid=0U;
    if(!map || !leg || !path_id || !path || !g || !route || !plan ||
       !(g->speed_mm_s>0.0f && g->speed_mm_s<=2000.0f)) return ZONE2_NAV_INPUT;
    if(map->valid!=1U || (map->occupied_mask&~ZONE2_GRID_MASK) ||
       !map->context.run_id || !map->context.layout_id || !map->context.map_generation ||
       (VEHICLE_RADAR_SCAN_ENABLE && !map->context.link_generation) || (map->context.start_id!=1U && map->context.start_id!=2U) ||
       map->context.zone!=map->context.start_id ||
       (VEHICLE_RADAR_SCAN_ENABLE?map->context.node_id!=RADAR_COMPETITION_NODE_ID:
       (!v9_locked||!V9_MapReady(map->context.start_id)||map->context.map_generation!=v9_revision||
        map->occupied_mask!=v9_committed))) return ZONE2_NAV_STALE_MAP;
    if(path->start!=leg->start || path->goal!=leg->goal) return ZONE2_NAV_IDENTITY;
    if(path->status)return ZONE2_NAV_STATUS;
    if(path_id==1U && (map->context.start_id==2U || (g->terminal.y_mm==ZONE2_QR_Y_MM || g->terminal.y_mm==FIELD_SCAN_Y_MM))) {
        if(!radar_waypoint(leg->start,&entry)) return ZONE2_NAV_FORMAT;
        return prepare_radar_geometry(map,leg,path_id,path,g,route,plan,&entry);
    }
    if(leg->start==0U && path->waypoint_count &&
       radar_waypoint(path->waypoints[0],&entry) && entry.x_mm==350.0f) {
        if(!radar_waypoint(leg->start,&entry)) return ZONE2_NAV_FORMAT;
        return prepare_radar_geometry(map,leg,path_id,path,g,route,plan,&entry);
    }
    return prepare_radar_geometry(map,leg,path_id,path,g,route,plan,0);
}

/* Scratch is owned by the navigation task, just like the active route. */
static Zone2NavRoute qr_departure;
static FusionPlan qr_departure_plan;
Zone2NavPathResult Zone2NavPath_PrepareQr(const Zone2NavMap *map,uint32_t startup,
    const radar_client_path_result_t *approach,const radar_client_path_result_t *departure,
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
    uint32_t i,join,attempt,inbound_count,inbound_corners,side_to_north=0U;
    if(startup) {
        if(!Zone2NavPath_Leg(map->context.start_id,0U,&inbound))return ZONE2_NAV_INPUT;
        g.terminal=scan;
        g.config.goal_heading_deg=90.0f;
        g.config.start_heading_deg=inbound.start_heading_deg;
        result=Zone2NavPath_PrepareGridLeg(map,&inbound,1U,approach,&g,route,plan);
        if(result!=ZONE2_NAV_OK)return result;
    }
    g.actual=scan;g.terminal=geometry->terminal;
    g.config.start_heading_deg=g.config.goal_heading_deg=90.0f;
    result=Zone2NavPath_PrepareGridLeg(map,&outbound,2U,departure,&g,&qr_departure,&qr_departure_plan);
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
    if(!Zone2NavPath_GridCenter(departure->waypoints[0],&first))
        return ZONE2_NAV_FORMAT;
    if(startup && scan.y_mm==ZONE2_QR_Y_MM && first.x_mm==scan.x_mm &&
       qr_departure.reference.points[1].y_mm>scan.y_mm && in->count>=3U) {
        const FusionPoint staging=in->points[in->count-2U];
        const FusionPoint side=in->points[in->count-3U];
        if(staging.x_mm==scan.x_mm && staging.y_mm==.5f*FIELD_GRID_SIZE_MM &&
           side.x_mm!=scan.x_mm && side.y_mm>=staging.y_mm && side.y_mm<=300.0f) {
            /* Approach the scan point diagonally from the side lane. */
            in->points[in->count-2U]=scan;
            in->count--;
            side_to_north=1U;
        }
    }
    inbound_count=in->count;
    inbound_corners=route->corner_mask;
    last=in->points[inbound_count-2U];
    for(attempt=0U;attempt<2U;attempt++) {
        uint32_t departure_index=1U,approach_splice=0U,departure_splice=0U,direct_stop=0U;
        float in_x,in_y,out_x,out_y,in_length,out_length,dot;
        join=in->count-1U;
        if(!attempt && first.x_mm!=scan.x_mm) {
            FusionPoint departure_point=qr_departure.reference.points[1];
            if(scan.y_mm==FIELD_SCAN_Y_MM && departure_point.x_mm==scan.x_mm &&
               departure_point.y_mm==0.5f*FIELD_GRID_SIZE_MM && qr_departure.reference.count>2U) {
                /* Drop the grid-center staging point when the lane is already on the scan line. */
                const FusionPoint lane=qr_departure.reference.points[2];
                if(lane.y_mm==scan.y_mm && (lane.x_mm-scan.x_mm)*(first.x_mm-scan.x_mm)>0.0f) {
                    departure_point=lane;
                    departure_index=2U;
                }
            }
            if(startup) {
                FusionPoint arrival;
                const uint32_t count=approach->waypoint_count;
                const uint8_t previous=count>1U?approach->waypoints[count-2U]:approach->start;
                if(!Zone2NavPath_GridCenter(previous,&arrival))return ZONE2_NAV_FORMAT;
                if(arrival.x_mm!=scan.x_mm) {
                    /* Stay on the arrival side selected by radar, including a U-turn. */
                    in->count--;
                    if(last.x_mm==scan.x_mm && last.y_mm==0.5f*FIELD_GRID_SIZE_MM)in->count--;
                    before=in->points[in->count-1U];
                    if(scan.y_mm==ZONE2_QR_Y_MM) {
                        uint32_t lane_index=departure_index;
                        FusionPoint lane=departure_point;
                        if(lane.x_mm==scan.x_mm && lane.y_mm==.5f*FIELD_GRID_SIZE_MM &&
                           lane_index+1U<qr_departure.reference.count)
                            lane=qr_departure.reference.points[++lane_index];
                        if(before.y_mm>=.5f*FIELD_GRID_SIZE_MM && before.y_mm<=scan.y_mm &&
                           lane.y_mm>=.5f*FIELD_GRID_SIZE_MM && lane.y_mm<=scan.y_mm &&
                           fabsf(before.x_mm-scan.x_mm)>160.0f && fabsf(lane.x_mm-scan.x_mm)>160.0f &&
                           (before.x_mm-scan.x_mm)*(arrival.x_mm-scan.x_mm)>0.0f &&
                           (lane.x_mm-scan.x_mm)*(first.x_mm-scan.x_mm)>0.0f) {
                            /* Stop at the scan point. Use the full lane on both sides when
                             * both legs fit the ordinary lateral profile (within 5 degrees). */
                            direct_stop=(before.x_mm-scan.x_mm)*(lane.x_mm-scan.x_mm)>0.0f ||
                                (scan.y_mm-before.y_mm<=.08748866f*fabsf(before.x_mm-scan.x_mm) &&
                                 scan.y_mm-lane.y_mm<=.08748866f*fabsf(lane.x_mm-scan.x_mm));
                            if(direct_stop)departure_index=lane_index;
                        }
                    }
                    if(!direct_stop && (before.y_mm!=scan.y_mm ||
                       (before.x_mm-scan.x_mm)*(arrival.x_mm-scan.x_mm)<=0.0f)) {
                        if(!append(in,(FusionPoint){scan.x_mm+copysignf(160.0f,arrival.x_mm-scan.x_mm),scan.y_mm}))
                            return ZONE2_NAV_CAPACITY;
                        approach_splice=1U;
                    }
                    if(!append(in,scan)) return ZONE2_NAV_CAPACITY;
                    join=in->count-1U;
                }
            }
            if(!direct_stop && (departure_point.y_mm!=scan.y_mm ||
               (departure_point.x_mm-scan.x_mm)*(first.x_mm-scan.x_mm)<=0.0f)) {
                if(!append(in,(FusionPoint){scan.x_mm+copysignf(160.0f,first.x_mm-scan.x_mm),scan.y_mm}))
                    return ZONE2_NAV_CAPACITY;
                departure_index=2U;
                departure_splice=1U;
            }
        }
        for(i=departure_index;i<qr_departure.reference.count;i++) {
            const uint32_t node=in->count;
            if(!append(in,qr_departure.reference.points[i]))return ZONE2_NAV_CAPACITY;
            if(in->count==node)continue;
            if(qr_departure.corner_mask&(1UL<<i))route->corner_mask|=1UL<<node;
            in->speed_mm_s[node-1U]=g.speed_mm_s;
        }
        before=in->points[join-1U];
        after=in->points[join+1U];
        route->qr_stop=attempt || direct_stop || (scan.x_mm-before.x_mm)*(after.x_mm-scan.x_mm)+
                                  (scan.y_mm-before.y_mm)*(after.y_mm-scan.y_mm)<0.0f;
        /* Leave room for the acceleration and braking outside the straight scan pass. */
        if(!route->qr_stop && approach_splice && departure_splice && before.y_mm==scan.y_mm &&
           after.y_mm==scan.y_mm) {
            before.x_mm=scan.x_mm+copysignf(ZONE2_QR_STRAIGHT_SIDE_MM,before.x_mm-scan.x_mm);
            after.x_mm=scan.x_mm+copysignf(ZONE2_QR_STRAIGHT_SIDE_MM,after.x_mm-scan.x_mm);
            in->points[join-1U]=before;
            in->points[join+1U]=after;
        }
        in_x=scan.x_mm-before.x_mm;
        in_y=scan.y_mm-before.y_mm;
        out_x=after.x_mm-scan.x_mm;
        out_y=after.y_mm-scan.y_mm;
        in_length=hypotf(in_x,in_y);
        out_length=hypotf(out_x,out_y);
        dot=in_x*out_x+in_y*out_y;
        /* An aligned pass also stops at the scan point during the initial route. */
        if(startup && dot>0.0f && fabsf(in_x*out_y-in_y*out_x)<.0001f*in_length*out_length)
            route->qr_stop=1U;
        in->speed_mm_s[join-1U]=route->qr_stop ||
            (!side_to_north && in_length>=ZONE2_QR_LONG_EDGE_MM)?g.speed_mm_s:ZONE2_QR_SPEED_MM_S;
        in->speed_mm_s[join]=route->qr_stop ||
            out_length>=ZONE2_QR_LONG_EDGE_MM?g.speed_mm_s:ZONE2_QR_SPEED_MM_S;
        if(startup && map->context.start_id==1U) {
            for(i=0U;i<join;i++) {
                const float dx=in->points[i+1U].x_mm-in->points[i].x_mm;
                const float dy=in->points[i+1U].y_mm-in->points[i].y_mm;
                /* Match the forward line profile's five-degree tolerance. */
                if(dy>=780.0f && fabsf(dx)<=.08748866f*dy)
                    in->speed_mm_s[i]=fminf(in->speed_mm_s[i],1200.0f);
            }
        }
        if(FusionReference_PrepareRadar(plan,in,0U,0U))break;
        if(attempt || (!direct_stop && !approach_splice && departure_index==1U &&
                       join==inbound_count-1U))
            return ZONE2_NAV_GEOMETRY;
        /* If the lateral splice is blocked, retain the checked radar centerlines. */
        in->count=inbound_count;
        in->points[inbound_count-2U]=last;
        in->points[inbound_count-1U]=scan;
        in->speed_mm_s[inbound_count-2U]=g.speed_mm_s;
        route->corner_mask=inbound_corners;
    }
    route->visited_mask|=qr_departure.visited_mask;
    route->qr_edge=(uint8_t)join;
    route->completed_legs=startup?2U:1U;
    return ZONE2_NAV_OK;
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
    Zone2NavLeg leg;
    float body_x,body_y,deviation,r,c,s,ex,ey,x;
    if(!Zone2NavPath_Leg(start_id,ZONE2_NAV_LEGS-1U,&leg) ||
       stopped!=1U || !(heading>=-3600.0f && heading<=3600.0f) ||
       !(pos_error>=0.0f && pos_error<=100.0f) || !(heading_error>=0.0f && heading_error<=5.0f)) return 0U;
    deviation=fabsf(wrap(heading-leg.goal_heading_deg));
    if(deviation>2.0f) return 0U;
    /* Return headings are axis aligned. Both extents increase up to 7 degrees off axis. */
    body_x=fabsf(leg.goal_heading_deg)==90.0f?VEHICLE_BODY_WIDTH_MM:VEHICLE_BODY_LENGTH_MM;
    body_y=fabsf(leg.goal_heading_deg)==90.0f?VEHICLE_BODY_LENGTH_MM:VEHICLE_BODY_WIDTH_MM;
    r=(deviation+heading_error)*(ZONE2_NAV_PI/180.0f);
    c=cosf(r);s=sinf(r);
    ex=(body_x*c+body_y*s)*0.5f+pos_error;
    ey=(body_y*c+body_x*s)*0.5f+pos_error;
    x=p.x_mm-(start_id==1U?FIELD_SIZE_MM-ZONE2_START_AREA_MM:0.0f);
    return x>=ex && x<=ZONE2_START_AREA_MM-ex &&
        p.y_mm>=ey && p.y_mm<=ZONE2_START_AREA_MM-ey;
}
