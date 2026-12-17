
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
    sweep_masks[(zone-1)*2+blocked]=g_zone2_astar_sweep_fallback_mask;
    CHECK(route.completed_legs==2U && route.qr_edge && route.qr_stop==(zone==1U));
    CHECK(near(plan.input.points[route.qr_edge].y_mm,350.0f));
    for(i=0U;i<reference.section_count;i++)
        CHECK(reference.sections[i].rolling_turn_exit!=ZONE2_RADAR_STATIONARY_TURN);
    for(i=0U;i<reference.span_count;i++) {
        const Zone2MotionSpan *span=&reference.spans[i];
        if(span->kind==SPAN_TURN || (span->kind==SPAN_BLEND && span->data.blend.delta_rad!=0)) turns++;
        if((span->kind==SPAN_LINE || span->kind==SPAN_S_LINE) &&
           near(span->data.line.to.x_mm,1200.0f) &&
           near(span->data.line.to.y_mm,350.0f)) {
            found++;
            CHECK(near(span->data.line.heading_rad/rad,90.0f));
            CHECK(near(span->data.line.exit,route.qr_stop?0.0f:400.0f));
        }
    }
    {
      uint32_t section,t; float best=1e9f; FusionMotionVector q,bestq={0};
      for(section=0;section<reference.section_count;section++)
       for(t=0;t<=reference.sections[section].duration_ms;t+=10){
        if(Zone2MotionReference_Sample(&reference,section,t,&q)){
         float d=hypotf(q.x-1200,q.y-350);
         if(d<best){best=d;bestq=q;}
        }
       }
      qr_metrics[(zone-1)*2+blocked][0]=best;
      qr_metrics[(zone-1)*2+blocked][1]=bestq.x;
      qr_metrics[(zone-1)*2+blocked][2]=bestq.y;
      qr_metrics[(zone-1)*2+blocked][3]=route.qr_stop;
      {
       uint32_t k,j,index=(zone-1)*2+blocked,located=0;
       float best80=1e9f;
       for(k=0;k<reference.section_count;k++){
        uint32_t end=0;
        for(j=0;j<reference.sections[k].span_count;j++){
         uint32_t si=reference.sections[k].first_span+j;
         Zone2MotionSpan *sp=&reference.spans[si];
         end+=sp->duration_ms;
         if((sp->kind==SPAN_LINE || sp->kind==SPAN_S_LINE) &&
            near(sp->data.line.to.x_mm,1200) && near(sp->data.line.to.y_mm,350)){
          FusionMotionVector b,c,a;
          CHECK(Zone2MotionReference_Sample(&reference,k,end,&b));
          CHECK(Zone2MotionReference_Sample(&reference,k,end-1,&a));
          CHECK(Zone2MotionReference_Sample(&reference,k,end+1,&c));
          CHECK(near(b.x,1200) && near(b.y,350));
          qr_pass_metrics[index][0]=end;
          qr_pass_metrics[index][1]=a.x;qr_pass_metrics[index][2]=a.y;
          qr_pass_metrics[index][3]=b.x;qr_pass_metrics[index][4]=b.y;
          qr_pass_metrics[index][5]=c.x;qr_pass_metrics[index][6]=c.y;
          qr_pass_metrics[index][7]=sp->data.line.exit;
          if(!route.qr_stop){
           CHECK(si+1<reference.span_count);
           CHECK(near(sp->data.line.exit,reference.spans[si+1].data.line.entry));
           CHECK(sp->data.line.exit>0 && sp->data.line.exit<=ZONE2_QR_SPEED_MM_S);
           CHECK(fabsf((b.x-a.x)-(c.x-b.x))<.001f && fabsf((b.y-a.y)-(c.y-b.y))<.001f);
          }
          located++;
         }
        }
        for(j=0;j<=reference.sections[k].duration_ms;j+=80){
         CHECK(Zone2MotionReference_Sample(&reference,k,j,&q));
         best80=fminf(best80,hypotf(q.x-1200,q.y-350));
        }
       }
       qr_pass_metrics[index][8]=best80;qr_pass_metrics[index][9]=located;
       CHECK(located==1);
      }
      CHECK(turns==(zone==2U));
      CHECK(found); /* The continuous reference must include the scan point. */
    }
}


static uint32_t s3_module_run,g_stage3_cycle_mode;
static float g_stage3_target_x[3]={6.7747145f,0.0f,5.1800671f};
static float S3_RingYaw(uint32_t ring,uint32_t storage)
{
 static const float rough[3]=VEHICLE_STAGE3_STANDALONE_RING_YAW_DEG;
 static const float flat[3]=VEHICLE_STAGE3_STORAGE_RING_YAW_DEG;
 return storage?flat[ring]:rough[ring];
}
static void S3_PlaceTarget(uint32_t ring,uint32_t storage,float *yaw,float *x)
{
 *yaw=S3_RingYaw(ring,storage);*x=g_stage3_target_x[ring];
 if(s3_module_run && g_stage3_cycle_mode!=2U && ring==1U){
  *yaw-=3.4473869f;*x+=5.3009320f;
 }
}

static void placement_cases(void)
{
 uint32_t run,mode,ring; float x,y;
 for(run=0;run<=6;run++)for(mode=0;mode<3;mode++)for(ring=0;ring<3;ring++){
  uint32_t storage=run && mode!=1;
  uint32_t enabled=run && mode!=2 && ring==1;
  g_stage3_target_x[0]=6.7747145f;g_stage3_target_x[1]=0.0f;g_stage3_target_x[2]=5.1800671f;
  s3_module_run=run;g_stage3_cycle_mode=mode;
  S3_PlaceTarget(ring,storage,&y,&x);
  CHECK(near(x,g_stage3_target_x[ring]+(enabled?5.3009320f:0)));
  CHECK(near(y,S3_RingYaw(ring,storage)-(enabled?3.4473869f:0)));
  CHECK(x>=0 && x<=170 && y>=0 && y<=270);
  if(enabled){
   float a=(y-S3_RingYaw(ring,storage))*rad;
   CHECK(fabsf((161+x)*cosf(a)-166)<.0001f);
   CHECK(fabsf(-(161+x)*sinf(a)-10)<.0001f);
  }
 }
}
static void retry_cases(void)
{
 uint32_t z,blocked; FusionPoint scan;
 for(z=1;z<=2;z++)for(blocked=0;blocked<=1;blocked++){
  static const uint8_t ids[]={14,12,2};
  CHECK(fixture(ids,3,90,90));
  map.context.zone=map.context.start_id=z;
  map.occupied_mask=blocked?(1U<<7):0;
  CHECK(Zone2NavPath_Station(2,&scan));
  geometry.terminal=scan;
  CHECK(near(scan.x_mm,1200) && near(scan.y_mm,350));
  v9_revision=17;v9_locked=1;v9_committed=map.occupied_mask;
    diag[di++]=Zone2NavPath_PrepareGridLeg(&map,&leg,2,&reply,&geometry,&route,&plan); CHECK(diag[di-1]==ZONE2_NAV_OK);
  CHECK(near(plan.input.points[plan.input.count-1].x_mm,1200));
  CHECK(near(plan.input.points[plan.input.count-1].y_mm,350));
 }
}
static void schedule_retry_cases(void)
{
 static Zone2NavSchedule s;
 FusionObservation pose; FieldStage1Plan stage1; uint32_t zone;
 CHECK(FieldMap_Stage1(&stage1));
 CHECK(near(stage1.stop.x_mm,1200) && near(stage1.stop.y_mm,350));
 CHECK(near(stage1.forward_cm,20) && near(stage1.nominal_scan_gap_mm,208.5f));
 for(zone=1;zone<=2;zone++){
  memset(&s,0,sizeof(s));memset(&pose,0,sizeof(pose));
  s.phase=ZONE2_SCHEDULE_REQUEST;s.leg=2;s.session=9;
  s.run_id=21;s.layout_id=2;s.start_id=zone;
  s.map.context=(Zone2NavContext){21,17,2,5,4,0,RADAR_COMPETITION_NODE_ID,0};
  s.map.context.start_id=s.map.context.zone=zone;s.map.valid=1;
  s.geometry.config.max_age_ms=200;
  s.plan.input.identity=(FusionIdentity){21,zone,17,2,1,0};
  s.route.qr_edge=1;s.route.reference.count=3;
  s.route.reference.points[1]=(FusionPoint){1200,350};
  pose.identity=s.plan.input.identity;pose.valid=1;pose.sample_ms=1000;
  pose.feedback_source=FUSION_MEASURED_FEEDBACK;pose.stopped=1;
  v9_revision=17;v9_locked=1;v9_committed=0;
  CHECK(!Zone2NavSchedule_RetryQr(&s,8,&pose,1000));
  pose.stopped=0;CHECK(!Zone2NavSchedule_RetryQr(&s,9,&pose,1000));pose.stopped=1;
  CHECK(!Zone2NavSchedule_RetryQr(&s,9,&pose,1201));
  CHECK(Zone2NavSchedule_RetryQr(&s,9,&pose,1000));
  CHECK(s.qr_returning && s.qr_retried && s.leg==1);
  CHECK(near(s.geometry.terminal.x_mm,1200) && near(s.geometry.terminal.y_mm,350));
  CHECK(!Zone2NavSchedule_RetryQr(&s,9,&pose,1000));
 }
}
static void resume_cases(void)
{
 uint32_t zone,blocked,i;
 for(zone=1;zone<=2;zone++)for(blocked=0;blocked<=1;blocked++){
  static const uint8_t north[]={2,12,14},east[]={2,4,14};
  const uint8_t *ids=blocked?east:north;
  CHECK(fixture(ids,3,90,90));map.context.zone=map.context.start_id=zone;
  map.occupied_mask=blocked?(1U<<7):0;
  CHECK(Zone2NavPath_GridCenter(2,&geometry.actual));
  CHECK(Zone2NavPath_Station(14,&geometry.terminal));
  v9_revision=17;v9_locked=1;v9_revision=17;v9_locked=1;v9_committed=map.occupied_mask;
  v9_revision=17;v9_locked=1;v9_committed=map.occupied_mask;
    CHECK(Zone2NavPath_PrepareQr(&map,0,0,&reply,&geometry,&route,&plan)==ZONE2_NAV_OK);
  CHECK(near(plan.input.points[route.qr_edge].x_mm,1200) && near(plan.input.points[route.qr_edge].y_mm,350));
  g_zone2_astar_sweep_fallback_mask=0;
  g_zone2_astar_sweep_fallback_mask=0;
    CHECK(Zone2MotionReference_PrepareRoute(&plan,&reference,&route));
    sweep_masks[(zone-1)*2+blocked]=g_zone2_astar_sweep_fallback_mask;
  CHECK(!route.qr_stop && reference.section_count==(blocked?2:1) && !g_zone2_astar_sweep_fallback_mask);
  for(i=0;i<reference.section_count && i<6;i++){
   FusionMotionVector q;
   Zone2MotionReference_Sample(&reference,i,reference.sections[i].duration_ms,&q);
   resume_stops[(zone-1)*2+blocked][i*2]=q.x;
   resume_stops[(zone-1)*2+blocked][i*2+1]=q.y;
  }
  resume_metrics[(zone-1)*2+blocked][0]=route.qr_stop;
  resume_metrics[(zone-1)*2+blocked][1]=reference.section_count;
  resume_metrics[(zone-1)*2+blocked][2]=g_zone2_astar_sweep_fallback_mask;
  {
   uint32_t found=0;
   for(i=0;i<reference.span_count;i++){
    const Zone2MotionSpan *sp=&reference.spans[i];
    if((sp->kind==SPAN_LINE || sp->kind==SPAN_S_LINE) &&
       near(sp->data.line.to.x_mm,1200) && near(sp->data.line.to.y_mm,350)){
     found++;
     resume_metrics[(zone-1)*2+blocked][3]=sp->data.line.exit;
     resume_metrics[(zone-1)*2+blocked][4]=reference.spans[i+1].data.line.entry;
     CHECK(sp->data.line.exit>0 && sp->data.line.exit<=400 &&
           near(sp->data.line.exit,reference.spans[i+1].data.line.entry));
    }
   }
   CHECK(found);
  }
 }
}

void test_entry(void)
{
    placement_cases();
    schedule_retry_cases();
    retry_cases();
    qr_case(1U,0U);
    qr_case(1U,1U);
    qr_case(2U,0U);
    qr_case(2U,1U);
    resume_cases();
    CHECK(unexpected_calls==0);
}

