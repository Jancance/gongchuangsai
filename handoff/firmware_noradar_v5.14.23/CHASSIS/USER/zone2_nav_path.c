#include "zone2_nav_path.h"
#include "field_map.h"
#include "zone2_fixed_routes_20261121.h"
#include <math.h>
#include <string.h>
#define ZONE2_START_AREA_MM 300.0f

uint32_t Zone2NavPath_Leg(uint8_t start_id,uint32_t index,Zone2NavLeg *leg)
{
    static const Zone2NavLeg legs[ZONE2_NAV_LEGS]={
        {0,2,90,90},{2,14,90,90},{14,10,90,-90},{10,22,-90,180},
        {22,14,180,90},{14,10,90,FIELD_COARSE_SECOND_ARRIVAL_HEADING_DEG},
        {10,22,FIELD_COARSE_SECOND_ARRIVAL_HEADING_DEG,FIELD_COARSE_SECOND_DEPARTURE_HEADING_DEG},
        {22,0,FIELD_COARSE_SECOND_DEPARTURE_HEADING_DEG,FIELD_COARSE_SECOND_DEPARTURE_HEADING_DEG}
    };
    if(!leg || index>=ZONE2_NAV_LEGS || (start_id!=1U && start_id!=2U)) return 0U;
    *leg=legs[index];
    if(start_id==1U) {
        if(index==0U) leg->start=4U;
        if(index+1U==ZONE2_NAV_LEGS) leg->goal=4U;
    }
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
uint32_t Zone2NavPath_LegTerminal(uint8_t start_id,uint32_t index,FusionPoint *point)
{
    Zone2NavLeg leg;
    if(!Zone2NavPath_Leg(start_id,index,&leg) || !Zone2NavPath_Station(leg.goal,point))return 0U;
    if(index==3U)point->x_mm=FIELD_STORAGE_FIRST_X_MM;
    if(index==4U){point->x_mm=FIELD_RAW_SECOND_X_MM;point->y_mm=FIELD_RAW_SECOND_Y_MM;}
    if(index==5U)point->x_mm=FIELD_COARSE_SECOND_X_MM;
    if(index==6U)point->y_mm=FIELD_STORAGE_SECOND_Y_MM;
    if(index+1U==ZONE2_NAV_LEGS) {
        point->x_mm=start_id==1U?FIELD_SIZE_MM-FIELD_RETURN2_STOP_X_MM:FIELD_RETURN2_EXTENSION_X_MM;
        point->y_mm=FIELD_RETURN2_Y_MM;
    }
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
/* Fixed corners are real polyline geometry, not fabricated radar map cells. */
static void fixed_corners(Zone2NavRoute *route)
{
 const FusionInput *in=&route->reference;uint32_t i;
 route->corner_mask=0U;
 for(i=1U;i+1U<in->count;i++) {
  const float ax=in->points[i].x_mm-in->points[i-1U].x_mm;
  const float ay=in->points[i].y_mm-in->points[i-1U].y_mm;
  const float bx=in->points[i+1U].x_mm-in->points[i].x_mm;
  const float by=in->points[i+1U].y_mm-in->points[i].y_mm;
  if(fabsf(ax*by-ay*bx)>0.000001f*hypotf(ax,ay)*hypotf(bx,by))route->corner_mask|=1UL<<i;
 }
}
static uint32_t prepare_fixed_geometry(Zone2NavRoute *route,FusionPlan *plan,FusionCheck *check)
{
 const FusionInput *in=&route->reference;uint32_t i,j;int32_t direction;
 fixed_corners(route);
 /* Finish the departure turn before either axis-aligned storage approach. */
 if(in->identity.path_id==4U || in->identity.path_id==7U)
    return FusionReference_Prepare(plan,in,check);
 if(FusionReference_Prepare(plan,in,check))return 1U;
 if(check->reason!=FUSION_GEOMETRY)return 0U;
 if(fabsf(fabsf(wrap(in->config.goal_heading_deg-in->config.start_heading_deg))-180.0f)<0.001f) {
  for(i=0U;i+2U<in->count;i++) {
   if(i && !(route->corner_mask&(1UL<<i)))continue;
   for(j=i+1U;j+1U<in->count;j++) {
    if(!(route->corner_mask&(1UL<<j)))continue;
    for(direction=-1;direction<=1;direction+=2)
     if(FusionReference_PrepareSplitHeading(plan,in,i,j,direction,check))return 1U;
   }
  }
 } else {
  for(i=1U;i+1U<in->count;i++)if((route->corner_mask&(1UL<<i)) &&
     FusionReference_PrepareHeadingAtNode(plan,in,i,check))return 1U;
 }
 return 0U;
}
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
    /* Depart directly from the measured coarse pose; no separate -X entry. */
    if(!append(in,g->actual)) return ZONE2_NAV_CAPACITY;
    /* First crossing holds field Y. The second reverses on the body axis to coarse X. */
    if(!force_return && (index==2U || index==5U)) {
        FusionPoint direct_end={g->terminal.x_mm,g->actual.y_mm};
        if(index==5U)direct_end=FusionReference_SecondSourceEnd(g->actual,g->terminal.x_mm);
        if(!append(in,direct_end))return ZONE2_NAV_CAPACITY;
        if(in->count!=2U)return ZONE2_NAV_COINCIDENT;
        in->speed_mm_s[0]=g->speed_mm_s;
        if(!prepare_fixed_geometry(route,plan,&check))
            return check.reason==FUSION_GEOMETRY?ZONE2_NAV_GEOMETRY:ZONE2_NAV_INPUT;
        goto prepared;
    }
    /* The fallback returns to named parking, then follows its safe suffix.
     * An already-arrived pose keeps its actual coordinates; never rebase it. */
    if(index==2U || index==5U) {
        if(!Zone2NavPath_LegTerminal(map->context.start_id,index-1U,&return_park)) return ZONE2_NAV_TERMINAL;
        if(!(g->config.position_tolerance_mm>=0.0f &&
             g->config.position_tolerance_mm<=g->config.position_budget_mm)) return ZONE2_NAV_INPUT;
        if(hypotf(g->actual.x_mm-return_park.x_mm,g->actual.y_mm-return_park.y_mm)>
             g->config.position_tolerance_mm) {
            if(!append(in,return_park)) return ZONE2_NAV_CAPACITY;
            route->return_stop_node=1U;
        }
    }
    if(index==3U || index==6U) {
        const FusionPoint corner={g->actual.x_mm,g->terminal.y_mm};
        if(!append(in,corner))return ZONE2_NAV_CAPACITY;
    } else {
        for(i=1U;i+1U<fixed->count;i++)
            if(!append(in,fixed->points[i]))return ZONE2_NAV_CAPACITY;
    }
    if(index+1U==ZONE2_NAV_LEGS && map->context.start_id==2U &&
       !append(in,(FusionPoint){FIELD_RETURN2_STOP_X_MM,FIELD_RETURN2_Y_MM}))return ZONE2_NAV_CAPACITY;
    if(!append(in,g->terminal)) return ZONE2_NAV_CAPACITY;
    if(in->count<2U) return ZONE2_NAV_COINCIDENT;
    for(i=0U;i+1U<in->count;i++) in->speed_mm_s[i]=g->speed_mm_s;
    if(!prepare_fixed_geometry(route,plan,&check))
        return check.reason==FUSION_GEOMETRY?ZONE2_NAV_GEOMETRY:ZONE2_NAV_INPUT;
prepared:
    if(force_return) {
        uint32_t center_node=0U;
        for(i=1U;i+1U<in->count;i++)
            if(fabsf(in->points[i].x_mm-FIELD_SIZE_MM*0.5f)<=0.01f &&
               fabsf(in->points[i].y_mm-ZONE2_QR_CENTER_Y_MM)<=0.01f)center_node=i;
        if(!center_node)return ZONE2_NAV_GEOMETRY;
        route->corner_mask|=1UL<<center_node;route->centerline_heading_split=1U;
    }
    route->preferred.travel_heading_deg=plan->hold_heading_deg;
    if(plan->turn_direction==-1) {
        route->preferred.first_deg=(int32_t)roundf(wrap(plan->hold_heading_deg-in->config.start_heading_deg));
        route->preferred.second_deg=(int32_t)roundf(wrap(in->config.goal_heading_deg-plan->hold_heading_deg));
        if(index!=5U || !FusionReference_SourceDirect(in)){
            route->alternate=(Zone2NavTurns){wrap(plan->hold_heading_deg+180.0f),90,90};
            route->has_alternate=1U;
        }
    } else route->preferred.first_deg=(int32_t)roundf(wrap(in->config.goal_heading_deg-in->config.start_heading_deg));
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
       leg.start!=14U || leg.goal!=10U ||
       !Zone2NavPath_LegTerminal((uint8_t)plan->input.identity.start_id,path-2U,&park)) return 0U;
    return hypotf(plan->input.points[1].x_mm-park.x_mm,
                  plan->input.points[1].y_mm-park.y_mm)<=0.01f &&
           hypotf(route->reference.points[1].x_mm-park.x_mm,
                  route->reference.points[1].y_mm-park.y_mm)<=0.01f;
}

static uint32_t inside_return(uint8_t start_id,FusionPoint p,float heading,float target_heading,float pos_error,float heading_error,uint32_t stopped)
{
    float x;
    if((start_id!=1U && start_id!=2U) || stopped!=1U || !(heading>=-3600.0f && heading<=3600.0f) ||
       !(pos_error>=0.0f && pos_error<=100.0f) || !(heading_error>=0.0f && heading_error<=5.0f) ||
       !(fabsf(wrap(heading-target_heading))<=2.0f)) return 0U;
    /* Return scoring checks the center. The route still validates the swept body. */
    x=p.x_mm-(start_id==1U?FIELD_SIZE_MM-ZONE2_START_AREA_MM:0.0f);
    return x>=0.0f && x<=ZONE2_START_AREA_MM &&
        p.y_mm>=0.0f && p.y_mm<=ZONE2_START_AREA_MM;
}

uint32_t Zone2NavPath_InsideReturn(uint8_t start_id,FusionPoint p,float heading,float pos_error,float heading_error,uint32_t stopped)
{
    return inside_return(start_id,p,heading,FIELD_COARSE_SECOND_DEPARTURE_HEADING_DEG,pos_error,heading_error,stopped);
}

uint32_t Zone2NavPath_ReturnComplete(const FusionInput *in,FusionPoint p,float heading,
    float pos_error,float heading_error,uint32_t stopped)
{
    if(!FusionReference_Return2Extension(in))
        return inside_return((uint8_t)in->identity.start_id,p,heading,in->config.goal_heading_deg,
            pos_error,heading_error,stopped);
    return stopped==1U && fabsf(wrap(heading-in->config.goal_heading_deg))<=2.0f &&
        pos_error>=0.0f && pos_error<=100.0f && heading_error>=0.0f && heading_error<=5.0f &&
        hypotf(p.x_mm-FIELD_RETURN2_EXTENSION_X_MM,p.y_mm-FIELD_RETURN2_Y_MM)<=pos_error;
}

Zone2NavPathResult Zone2NavPath_PrepareFixedQr(const Zone2NavMap *map,
    uint32_t startup,uint32_t returning,const Zone2NavGeometry *g,
    Zone2NavRoute *route,FusionPlan *plan)
{
    FusionInput *in;FusionCheck check;FusionPoint stage;uint32_t i,edge;
    if(plan)plan->valid=0U;
    if(!map || !g || !route || !plan || map->valid!=1U ||
       !map->context.run_id || !map->context.layout_id ||
       !map->context.map_generation || (map->context.start_id!=1U && map->context.start_id!=2U) ||
       !(g->speed_mm_s>0.0f && g->speed_mm_s<=2000.0f))return ZONE2_NAV_INPUT;
    edge=map->context.start_id==2U;
    stage=(FusionPoint){edge?ZONE2_QR_STAGE_X_MM:FIELD_SCAN_X_MM,
        edge?ZONE2_QR_STAGE_Y_MM:ZONE2_QR_RIGHT_STAGE_Y_MM};
    memset(route,0,sizeof(*route));in=&route->reference;
    in->identity=(FusionIdentity){map->context.run_id,map->context.start_id,map->context.map_generation,
        map->context.layout_id,startup?1U:2U,returning?1U:0U};
    in->model_only=1U;in->config=g->config;
    in->config.start_heading_deg=in->config.goal_heading_deg=90.0f;
    in->config.body_length_mm=VEHICLE_BODY_LENGTH_MM;
    in->config.body_width_mm=VEHICLE_BODY_WIDTH_MM;in->config.geometry=g_chassis_geometry;
    if(!append(in,g->actual))return ZONE2_NAV_CAPACITY;
    if(returning) {
        /* Left-area retry uses the bottom border; right-area retry follows its
         * previously validated continuous approach. QR reception remains closed. */
        if(!append(in,(FusionPoint){FIELD_RAW_X_MM,edge?ZONE2_QR_Y_MM:ZONE2_QR_CENTER_Y_MM}))
            return ZONE2_NAV_CAPACITY;
        if(!edge && !append(in,(FusionPoint){FIELD_SCAN_X_MM,ZONE2_QR_CENTER_Y_MM}))return ZONE2_NAV_CAPACITY;
        if(!append(in,stage))return ZONE2_NAV_CAPACITY;
    } else {
        /* Prefer an outer route where it is equally short and continuously feasible.
         * Both approaches cross QR without an intermediate STOP. */
        if(startup && !edge && !append(in,(FusionPoint){FIELD_RAW_X_MM,240.0f}))return ZONE2_NAV_CAPACITY;
        if(!append(in,stage) || !append(in,(FusionPoint){FIELD_SCAN_X_MM,ZONE2_QR_Y_MM}))return ZONE2_NAV_CAPACITY;
        route->qr_edge=(uint8_t)(in->count-1U);
        if(!edge && !append(in,(FusionPoint){FIELD_SCAN_X_MM,ZONE2_QR_CENTER_Y_MM}))return ZONE2_NAV_CAPACITY;
        if(!append(in,(FusionPoint){FIELD_RAW_X_MM,edge?ZONE2_QR_Y_MM:ZONE2_QR_CENTER_Y_MM}) ||
           !append(in,(FusionPoint){FIELD_RAW_X_MM,FIELD_RAW_Y_MM}))return ZONE2_NAV_CAPACITY;
        route->completed_legs=startup?2U:1U;
    }
    for(i=0U;i+1U<in->count;i++)in->speed_mm_s[i]=g->speed_mm_s;
    if(!prepare_fixed_geometry(route,plan,&check))return ZONE2_NAV_GEOMETRY;
    route->preferred.travel_heading_deg=90.0f;
    return ZONE2_NAV_OK;
}
