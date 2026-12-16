/* Single MCU owner: real preparation -> visual alignment -> two beeps ->3pieces.
 * Pi supplies observations only. Existing motion, freshness and STOP semantics apply.
 * States0idle,1prepare,2observe-align,3move,4finish,5hold/beep,6observe-pick,
 * 7committed-piece,8done,9fault. No host decisions between the single start and done. */
#include "Buzzer.h"
#include "saoma.h"
#include "screen.h"
#include <stdio.h>
#include <stdlib.h>
extern volatile uint32_t g_source_align_direction,g_source_align_command_seq,g_source_align_chain_active;
extern volatile float g_source_align_distance_mm;
volatile uint32_t g_source_cycle_request,g_source_cycle_state,g_source_cycle_fault;
volatile uint32_t g_source_cycle_run,g_source_cycle_pose,g_source_cycle_item,g_source_cycle_prep;
volatile uint32_t g_source_cycle_colors[3]={0U,0U,0U};
volatile float g_source_cycle_yaw[3]={195.0f,165.0f,180.0f};
volatile float g_source_cycle_extension[3]={164.0708363f,165.9699163f,0.0f};
volatile uint32_t g_source_cycle_rx,g_source_cycle_rx_bad,g_source_cycle_tx,g_source_cycle_rejected;
volatile uint32_t g_source_cycle_body_steps,g_source_cycle_beeps,g_source_cycle_beep_started,g_source_cycle_beep_done;
volatile uint32_t g_source_cycle_started,g_source_cycle_done,g_source_cycle_piece_ms[3];
volatile uint32_t g_source_cycle_scheduled,g_source_cycle_due_tick,g_source_cycle_planned_region;
volatile uint32_t g_source_cycle_start_delay_ms[3],g_source_cycle_start_lag_ms;
volatile uint32_t g_source_cycle_grip_command_ms[3];
volatile int32_t g_source_cycle_right_milli_mm,g_source_cycle_forward_milli_mm;
volatile uint32_t g_source_cycle_error_milli_mm;
static uint32_t sc_pending,sc_step_sequence,sc_frame,sc_rx_tick,sc_frame_age;
static uint32_t sc_stream_started;
volatile uint32_t sc_pixel_milli; /* Diagnostic only. */
static uint32_t sc_valid,sc_target_ready,sc_colors[3],sc_used,sc_active,sc_last_byte;
static uint32_t sc_continuous,sc_target_color;
static uint32_t SC_InitialObserveAllowed(void)
{
 return g_source_cycle_state==1U && g_source_cycle_prep==4U &&
  g_it_axes==(SPF_DM|SPF_EXT) && g_it_dm_deg==180.0f && g_it_extension_mm==65.0f &&
  it_at_top();
}
static uint32_t sc_beep_started,sc_last_tx;
volatile uint32_t g_source_cycle_pick_beeps,g_source_cycle_pick_beep_pending;
volatile uint32_t g_source_cycle_pick_beep_ms[3];
static void SC_PickBeep(uint32_t now)
{
 if(!g_source_cycle_pick_beep_pending || Buzzer_IsBusy())return;
 if(g_source_cycle_pick_beeps<3U)g_source_cycle_pick_beep_ms[g_source_cycle_pick_beeps]=now;
 g_source_cycle_pick_beeps++;g_source_cycle_pick_beep_pending--;
 Buzzer_StartTimed(1U,80U,80U);
}
static char sc_input[256];
static uint32_t sc_gate,sc_stable_ms,sc_stop_age,sc_rotation_mdeg;
volatile uint32_t g_source_first_gate,g_source_first_stop_age,g_source_rotation_mdeg;
/* TaskA owns scanner queue/parser and screen. CAN owns task validation and
 * publishes locked_run last; the mailbox stays immutable until consumed. */
extern volatile uint32_t g_scan_display_result,g_scan_display_count;
volatile uint32_t g_source_scan_owner_run,g_source_scan_locked_run;
volatile uint32_t g_source_scan_pending,g_source_scan_accept,g_source_scan_result;
volatile uint32_t g_source_scan_frame_start_ms,g_source_scan_frame_end_ms;
volatile uint32_t g_source_scan_rejected,g_source_scan_displayed_run;
char g_source_scan_code[16];
static uint32_t sc_scan_seen;
static volatile uint32_t sc_bound_batch;
static uint32_t sc_bound_slots[3];
static uint32_t sc_transport;
/* All three current-item alternatives are computed before accepting a grasp.
 * A forecast never selects an actuator target; the fresh final packet does. */
typedef struct {float yaw,extension;uint32_t slot,color;} SC_Plan;
static SC_Plan sc_plan[3][3];
static uint32_t sc_plan_run,sc_plan_item;
volatile uint32_t g_source_plan_ready,g_source_plan_builds,g_source_plan_hits;
static void SC_WarmPlans(void)
{
 uint32_t i,j,k,color;
 if(g_source_cycle_item>=3U)return;
 if(sc_plan_run==g_source_cycle_run && sc_plan_item==g_source_cycle_item && g_source_plan_ready)return;
 g_source_plan_ready=0U;
 for(k=0U;k<3U;k++){
  color=g_source_cycle_colors[k];if(color<1U || color>6U)return;
  j=k;
  if(sc_bound_batch){for(j=0U;j<3U && sc_bound_slots[j]!=color;j++){}if(j==3U)return;}
  for(i=0U;i<3U;i++){
   sc_plan[k][i].yaw=g_source_cycle_yaw[i];sc_plan[k][i].extension=g_source_cycle_extension[i];
   sc_plan[k][i].slot=j+1U;sc_plan[k][i].color=color;
  }
 }
 sc_plan_run=g_source_cycle_run;sc_plan_item=g_source_cycle_item;
 g_source_plan_builds++;g_source_plan_ready=1U;
}
void SourceCycle_ScanService(void)
{
#if SOURCE_CYCLE_TEST_215
 /* Independent debug mode does not own the scanner, its mailbox or display. */
 return;
#else
 uint32_t run=g_source_cycle_run,state=g_source_cycle_state;
 if(sc_bound_batch)return;
 if(state==1U && g_source_scan_owner_run!=run){
  SAOMA_EnableReceive();
  taskENTER_CRITICAL();
  sc_scan_seen=g_saoma_accept_count;g_source_scan_pending=0U;
  g_source_scan_result=0U;g_source_scan_code[0]='\0';
  g_source_scan_owner_run=run;
  taskEXIT_CRITICAL();
 }
 if(g_source_scan_locked_run==run && run){
  if(g_source_scan_displayed_run!=run){
   g_scan_display_result=Screen_ShowTaskCode(g_source_scan_code);
   if(g_scan_display_result==SCREEN_OK)g_scan_display_count++;
   g_source_scan_displayed_run=run;
  }
  return;
 }
 if(state!=1U || !run || g_source_scan_owner_run!=run || g_source_scan_pending)return;
 taskENTER_CRITICAL();
 if(g_source_cycle_state==1U && g_source_cycle_run==run &&
    g_source_scan_owner_run==run && g_source_scan_locked_run!=run &&
    !g_source_scan_pending && SAOMA_DataReady && g_saoma_accept_count!=sc_scan_seen){
  memcpy(g_source_scan_code,SAOMA_Data,16U);
  g_source_scan_accept=g_saoma_accept_count;g_source_scan_result=g_saoma_last_result;
  g_source_scan_frame_start_ms=g_saoma_frame_start_ms;
  g_source_scan_frame_end_ms=g_saoma_frame_end_ms;
  sc_scan_seen=g_saoma_accept_count;SAOMA_DataReady=0U;
  g_source_scan_pending=1U;
 }
 taskEXIT_CRITICAL();
#endif
}
static uint32_t SC_ScanTask(void)
{
#if SOURCE_CYCLE_TEST_215
 /* User test order only: yellow, red, black; not a four-part scanned task. */
 g_source_cycle_colors[0]=2U;g_source_cycle_colors[1]=1U;g_source_cycle_colors[2]=5U;
 return 1U;
#else
 uint32_t i,accepted;char code[16];
 if(g_source_scan_locked_run==g_source_cycle_run)return 1U;
 if(g_source_scan_owner_run!=g_source_cycle_run || !g_source_scan_pending)return 0U;
 taskENTER_CRITICAL();
 memcpy(code,g_source_scan_code,16U);
 accepted=g_source_scan_result;
 taskEXIT_CRITICAL();
 /* Task mailbox has no actuator access. Full rule semantics stay centralized. */
 if(accepted==1U && Vision_SetTask(code,1U,g_source_cycle_run)){
  for(i=0U;i<3U;i++)g_source_cycle_colors[i]=g_vis_task_colors[i];
  taskENTER_CRITICAL();
  g_source_scan_locked_run=g_source_cycle_run;
  g_source_scan_pending=0U;
  taskEXIT_CRITICAL();
  return 1U;
 }
 g_source_scan_rejected++;
 taskENTER_CRITICAL();g_source_scan_pending=0U;taskEXIT_CRITICAL();
 return 0U;
#endif
}
void SourceCycle_KeyEvent(void)
{
 if(g_source_cycle_state==0U)g_source_cycle_request=1U;
 else if(g_source_cycle_state<8U)g_source_cycle_request=9U;
}
static uint16_t SC_Crc(const char *p,uint32_t n)
{
 uint16_t c=0xffffU;uint32_t i,j;
 for(i=0;i<n;i++){c^=(uint16_t)(uint8_t)p[i]<<8;
  for(j=0;j<8;j++)c=(uint16_t)((c&0x8000U)?((uint32_t)c<<1)^0x1021U:(uint32_t)c<<1);}
 return c;
}
#define SC_VISION_MAX_AGE_MS 200U
volatile uint32_t g_source_edge_turn_present;
volatile int32_t g_source_edge_turn_mdeg;
/* The final comma is part of the protected payload. Exclude the CRC from field parsing. */
static uint32_t SC_ReadFields(const char *p,const char *end,uint32_t signed_fields,
 uint32_t *fields,uint32_t capacity)
{
 uint32_t count=0U;
 while(p<end && count<capacity){
  uint32_t value=0U,negative=0U,digit,limit=UINT32_MAX;
  if(signed_fields&(1UL<<count)){
   limit=INT32_MAX;
   if(*p=='-'){negative=1U;p++;}
  }
  if(p==end || *p<'0' || *p>'9')return 0U;
  do {
   digit=(uint32_t)(*p-'0');
   if(value>(limit-digit)/10U)return 0U;
   value=value*10U+digit;p++;
  }while(p<end && *p>='0' && *p<='9');
  if(p==end || *p++!=',')return 0U;
  fields[count++]=negative?0U-value:value;
 }
 return p==end?count:0U;
}
static uint32_t SC_VisionFresh(uint32_t now,uint32_t rx,uint32_t age)
{
 const uint32_t limit=g_source_cycle_state==2U?APP_ZONE2_XY_VISION_AGE_MS:SC_VISION_MAX_AGE_MS;
 return age<=limit && (uint32_t)(now-rx)<=limit-age;
}
#if APP_ZONE2_MISSION_ENABLE && !APP_MOTOR_OFFLINE_ONLY
static uint32_t sc_side_retry_frame,sc_side_retry_start;
#endif
static void SC_Pose(void)
{
 sc_last_tx=(uint32_t)xTaskGetTickCount()-100U;
 if(++g_source_cycle_pose==0U)g_source_cycle_pose=1U;
 sc_valid=sc_frame=0U;
#if APP_ZONE2_MISSION_ENABLE && !APP_MOTOR_OFFLINE_ONLY
 sc_side_retry_frame=0U;
#endif
 g_source_edge_turn_present=0U;
 g_source_edge_turn_mdeg=0;
}
#if APP_ZONE2_MISSION_ENABLE && !APP_MOTOR_OFFLINE_ONLY
#include "source_side_position10.inc"
#endif

static void SC_Fail(uint32_t why)
{
#if APP_ZONE2_MISSION_ENABLE && !APP_MOTOR_OFFLINE_ONLY
 SC_SideAbort();
#endif
 if(!g_source_cycle_fault)g_source_cycle_fault=why;
 g_source_cycle_scheduled=0U;
 g_source_cycle_state=9U;
 if(Low_Busy())g_low_request=9U;
 else if(g_it_state==1U)g_it_request=9U;
 if(SourceBodyStep_Busy())g_source_body_step_request=9U;
}
static uint32_t SC_ObservationValid(uint32_t now)
{return sc_valid && sc_frame && SC_VisionFresh(now,sc_rx_tick,sc_frame_age);}
#if APP_ZONE2_MISSION_ENABLE
#include "v9.h"
/* OP1/OP3/OX1: run pose seq valid cx cy tx ty forwardAxis rightAxis mode age.
 * Coordinates are native millipixels. Axis 1/2 selects U/V, 3/4 negates U/V.
 * Positive feedback in the image from a positive body move needs negative gain. */
static float Pixel_Axis(uint32_t axis,float du,float dv)
{
 float e=(axis&1U)?du:dv;
 return axis>2U?-e:e;
}
static int32_t Pixel_XYTolerance(uint32_t mode,uint32_t stage)
{
 if(mode==APP_ZONE2_ROUGH || mode==APP_ZONE2_STORAGE_BASE)
  return stage==2U?APP_ZONE2_RING_FINE_XY_TOL_MPX:APP_ZONE2_RING_COARSE_XY_TOL_MPX;
 return APP_ZONE2_XY_TOL_MPX;
}
static uint32_t Pixel_Decode(V9Speed *s,const uint32_t *f,uint32_t now,uint32_t mode,uint32_t stage)
{
 float x,y,k;
 int32_t tolerance;
 if(!f[2] || f[3]>1U || f[10]!=mode || f[11]>0x7fffffffU ||
    f[4]>32000000U || f[5]>32000000U || f[6]>32000000U || f[7]>32000000U ||
    f[8]<1U || f[8]>4U || f[9]<1U || f[9]>4U || !((f[8]^f[9])&1U))return 0U;
 s->run=f[0];s->pose=f[1];s->seq=f[2];s->mode=mode;s->stage=stage;s->stamp=now-f[11];
 s->cx=(int32_t)((f[4]+500U)/1000U);s->cy=(int32_t)((f[5]+500U)/1000U);
 s->ex=(int32_t)f[4]-(int32_t)f[6];s->ey=(int32_t)f[5]-(int32_t)f[7];
 s->hwt=1U;
 if(!f[3] || f[11]>APP_ZONE2_XY_VISION_AGE_MS)return 1U;
 tolerance=Pixel_XYTolerance(mode,stage);
 /* P-only initial tuning. Exactly one update per accepted sequence. */
 x=abs(s->ex)<=tolerance?0.0f:(float)s->ex*.001f;
 y=abs(s->ey)<=tolerance?0.0f:(float)s->ey*.001f;
 k=fminf(.68f,55.0f/fmaxf(1.0f,hypotf(x,y)));
 s->vx=(int32_t)lroundf(1000.0f*k*Pixel_Axis(f[8],x,y));
 s->vy=(int32_t)lroundf(-1000.0f*k*Pixel_Axis(f[9],x,y));
 s->lock=(x==0 && y==0);s->valid=s->lock?1U:2U;
 return 1U;
}
static void Pixel_Publish(V9Speed s,uint32_t now)
{
 taskENTER_CRITICAL();
 v9_observation=s;v9_cancel=!s.valid;
 taskEXIT_CRITICAL();
 Pixel_Record(s.run,PX_RX,now);
 if(s.valid)Pixel_Record(s.run,PX_VALID,now);
}
#endif
static void SC_Line(uint32_t now)
{
 unsigned long run,pose,seq,valid,norm,ready,left,right,down,age,color=0,delay0=0,delay1=0,delay2=0;long dx,dy;
 unsigned long gate0=0,stable0=0,stop0=0,angle0=0;
 uint32_t pixel_packet,pixel_milli=0U,legacy;
 uint32_t f[24]={0};
 int32_t edge_turn=0;
 int n=0,count;uint32_t crc,continuous,extended,heading;
 if(sc_used && sc_input[sc_used-1U]=='\r')sc_used--;
 sc_input[sc_used]='\0';
 legacy=!strncmp(sc_input,"OA1,",4U)||!strncmp(sc_input,"OA3,",4U);
 pixel_packet=!strncmp(sc_input,"OP1,",4U)||!strncmp(sc_input,"OP3,",4U);
 extended=!strncmp(sc_input,"OA3,",4U)||!strncmp(sc_input,"OC3,",4U)||!strncmp(sc_input,"OP3,",4U);
 heading=!strncmp(sc_input,"OC4,",4U);
 continuous=extended || !strncmp(sc_input,"OC2,",4U);
 if(legacy){
  uint32_t f[21],size=extended?21U:13U;
  if(sc_used<=8U || SC_ReadFields(sc_input+4,sc_input+sc_used-4U,0x30U,f,size)!=size){
   g_source_cycle_rx_bad++;return;
  }
  run=f[0];pose=f[1];seq=f[2];valid=f[3];dx=(int32_t)f[4];dy=(int32_t)f[5];norm=f[6];
  ready=f[7];left=f[8];right=f[9];down=f[10];age=f[11];pixel_milli=f[size-1U];
  if(extended){
   color=f[12];delay0=f[13];delay1=f[14];delay2=f[15];gate0=f[16];stable0=f[17];
   stop0=f[18];angle0=f[19];
  }
  count=(int)size-1;n=(int)(sc_used-4U);
 }else if(pixel_packet){
  uint32_t size=extended?24U:12U;
  if(sc_used<=8U || SC_ReadFields(sc_input+4,sc_input+sc_used-4U,0U,f,size)!=size){
   g_source_cycle_rx_bad++;return;
  }
  run=f[0];pose=f[1];seq=f[2];valid=f[3];dx=dy=0;norm=0U;
  ready=left=right=down=0U;age=f[11];
  if(extended){
   ready=f[12];left=f[13];right=f[14];down=f[15];
   color=f[16];delay0=f[17];delay1=f[18];delay2=f[19];gate0=f[20];stable0=f[21];
   stop0=f[22];angle0=f[23];
  }
  count=extended?20:12;n=(int)(sc_used-4U);
 }else if(heading){
  uint32_t fields[13];
  if(sc_used<=8U || SC_ReadFields(sc_input+4,sc_input+sc_used-4U,
     (1UL<<4)|(1UL<<5)|(1UL<<12),fields,13U)!=13U){g_source_cycle_rx_bad++;return;}
  run=fields[0];pose=fields[1];seq=fields[2];valid=fields[3];
  dx=(int32_t)fields[4];dy=(int32_t)fields[5];norm=fields[6];
  ready=fields[7];left=fields[8];right=fields[9];down=fields[10];age=fields[11];
  edge_turn=(int32_t)fields[12];count=13;n=(int)(sc_used-4U);
 }else if(extended)count=sscanf(sc_input,"OC3,%lu,%lu,%lu,%lu,%ld,%ld,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%n",
  &run,&pose,&seq,&valid,&dx,&dy,&norm,&ready,&left,&right,&down,&age,&color,&delay0,&delay1,&delay2,&gate0,&stable0,&stop0,&angle0,&n);
 else if(continuous)count=sscanf(sc_input,"OC2,%lu,%lu,%lu,%lu,%ld,%ld,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%n",
  &run,&pose,&seq,&valid,&dx,&dy,&norm,&ready,&left,&right,&down,&age,&color,&delay0,&delay1,&delay2,&n);
 else count=sscanf(sc_input,"OC1,%lu,%lu,%lu,%lu,%ld,%ld,%lu,%lu,%lu,%lu,%lu,%lu,%n",
  &run,&pose,&seq,&valid,&dx,&dy,&norm,&ready,&left,&right,&down,&age,&n);
 if(count!=(extended?20:(continuous?16:(heading?13:12))) || n<=0 || (uint32_t)n+4U!=sc_used){g_source_cycle_rx_bad++;return;}
 {uint32_t i;crc=0U;for(i=0;i<4U;i++){
  char h=sc_input[n+(int)i];uint32_t v;
  if(h>='0' && h<='9')v=(uint32_t)(h-'0');
  else if(h>='A' && h<='F')v=(uint32_t)(h-'A'+10);
  else {g_source_cycle_rx_bad++;return;}crc=(crc<<4)|v;
 }}
 if(crc!=SC_Crc(sc_input,(uint32_t)n) || valid>1UL || ready>1UL || color>6UL ||
    delay0>0x7fffffffUL || delay1>0x7fffffffUL || delay2>0x7fffffffUL ||
    left>6UL || right>6UL || down>6UL || seq==0UL || seq>0xffffffffUL ||
    norm>0xffffffffUL || dx<-2147483647L || dx>2147483647L || dy<-2147483647L || dy>2147483647L){g_source_cycle_rx_bad++;return;}
 if(gate0>2UL || stable0>0xffffffffUL || stop0>0xffffffffUL || angle0>360000UL ||
    (heading && (ready || left || right || down || edge_turn<-90000 || edge_turn>90000))){
  g_source_cycle_rx_bad++;return;
 }
 if(run!=g_source_cycle_run || pose!=g_source_cycle_pose ||
   (g_source_cycle_state!=2U && (heading || g_source_cycle_state!=6U)) ||
   (sc_frame && (int32_t)((uint32_t)seq-sc_frame)<=0) || age>0x7fffffffUL)return;
 if((pixel_packet || legacy) && g_source_cycle_state!=2U)return;
 if(sc_bound_batch && g_source_cycle_state==2U && !pixel_packet && !legacy)return;
#if APP_ZONE2_MISSION_ENABLE
 if(legacy){
  V9Speed sample={0};
  sample.run=run;sample.pose=pose;sample.seq=seq;sample.mode=1U;sample.stamp=now-age;
  sample.legacy=1U;sample.valid=valid && age<=200U;sample.lock=sample.valid && norm<=10000U;
  Pixel_Publish(sample,now);
  valid=sample.valid;
 }else if(pixel_packet){
  V9Speed sample={0};
  if(!sc_bound_batch || !Pixel_Decode(&sample,f,now,1U,0U)){g_source_cycle_rx_bad++;return;}
  Pixel_Publish(sample,now);
  pixel_milli=(uint32_t)fmaxf(fabsf((float)sample.ex),fabsf((float)sample.ey));
 }
#endif
 sc_pixel_milli=pixel_milli;
 sc_frame=(uint32_t)seq;sc_rx_tick=now;sc_frame_age=(uint32_t)age;
 sc_continuous=continuous;sc_valid=(uint32_t)valid;sc_target_ready=sc_continuous?(uint32_t)ready:0U;
 g_source_edge_turn_present=heading;
 g_source_edge_turn_mdeg=edge_turn;
 sc_target_color=(uint32_t)color;
 sc_gate=extended?(uint32_t)gate0:0U;sc_stable_ms=(uint32_t)stable0;
 sc_stop_age=(uint32_t)stop0;sc_rotation_mdeg=(uint32_t)angle0;
 g_source_cycle_start_delay_ms[0]=(uint32_t)delay0;g_source_cycle_start_delay_ms[1]=(uint32_t)delay1;g_source_cycle_start_delay_ms[2]=(uint32_t)delay2;
 if(g_source_cycle_state==2U && SC_ObservationValid(now)){
  g_source_cycle_right_milli_mm=(int32_t)dx;g_source_cycle_forward_milli_mm=(int32_t)dy;
  g_source_cycle_error_milli_mm=(uint32_t)norm;
 }
 sc_colors[0]=(uint32_t)left;sc_colors[1]=(uint32_t)right;sc_colors[2]=(uint32_t)down;
 g_source_cycle_rx++;
 if(g_source_cycle_state==6U && SC_ObservationValid(now)){
  g_vis_mat_left=sc_colors[0];g_vis_mat_right=sc_colors[1];g_vis_mat_down=sc_colors[2];
  g_vis_mat_cycle++;g_vis_mat_tick=now;g_vis_material_valid=1U;
 }
}
static uint32_t SourceCycle_SharedByte(uint8_t b,uint32_t now,uint32_t binary_active)
{
 if(sc_active && (uint32_t)(now-sc_last_byte)>=200U)sc_active=sc_used=0U;
 if(!sc_active){if(binary_active || b!='O')return 0U;sc_active=1U;sc_used=0U;}
 sc_last_byte=now;
 if(b=='\n'){SC_Line(now);sc_active=sc_used=0U;return 1U;}
 if(b<32U && b!='\r'){sc_active=sc_used=0U;g_source_cycle_rx_bad++;return 1U;}
 if(sc_used>=sizeof(sc_input)-1U){sc_active=sc_used=0U;g_source_cycle_rx_bad++;return 1U;}
 sc_input[sc_used++]=(char)b;return 1U;
}
static void SourceCycle_Telemetry(uint32_t now)
{
 char wire[256];int n;
 if((uint32_t)(now-sc_last_tx)<100U)return;
 n=snprintf(wire,sizeof(wire),"SC3,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,",
  (unsigned long)g_source_cycle_run,(unsigned long)g_source_cycle_state,(unsigned long)g_source_cycle_pose,
  (unsigned long)g_source_cycle_prep,(unsigned long)g_source_cycle_item,
  (unsigned long)g_source_cycle_colors[0],(unsigned long)g_source_cycle_colors[1],(unsigned long)g_source_cycle_colors[2],
  (unsigned long)g_low_accepted_sequence,(unsigned long)g_low_done_sequence,(unsigned long)g_low_phase,
  (unsigned long)g_source_cycle_scheduled,(unsigned long)((g_source_cycle_scheduled && (int32_t)(g_source_cycle_due_tick-now)>0)?g_source_cycle_due_tick-now:0U),
  (unsigned long)(g_source_cycle_beep_started!=0U),(unsigned long)(g_source_cycle_beep_done!=0U),
  (unsigned long)(g_source_cycle_beep_started?now-g_source_cycle_beep_started:0U));
 if(n<=0 || (uint32_t)n>=sizeof(wire)-7U)return;
 snprintf(wire+n,sizeof(wire)-(uint32_t)n,"%04X\r\n",SC_Crc(wire,(uint32_t)n));
#if APP_ZONE2_MISSION_ENABLE
 if(sc_bound_batch){
  if(RegionPlacement_Send(wire,(uint16_t)((uint32_t)n+6U),g_source_cycle_run,
                         g_source_cycle_pose,g_source_cycle_item,now)){
   sc_last_tx=now;g_source_cycle_tx++;
  }
  return;
 }
#endif
 if(USART6_VisionSend((const uint8_t*)wire,(uint16_t)((uint32_t)n+6U))){sc_last_tx=now;g_source_cycle_tx++;}
}
/* Forecasts prepare camera-neutral outputs only; XYZ still needs a fresh final observation. */
volatile uint32_t g_source_forecast_prepared,g_source_forecast_region,g_source_forecast_eta_ms;
volatile float g_source_forecast_yaw,g_source_forecast_extension;
static uint32_t sc_forecast_run,sc_forecast_item;
static void SC_PrepareForecast(void)
{
 uint32_t i,region=0U,slot;
 if(sc_valid || !sc_continuous || sc_gate || !sc_frame ||
    sc_target_color!=g_source_cycle_colors[g_source_cycle_item] ||
    !g_source_plan_ready || g_it_state!=2U || g_it_request || Low_Busy() ||
    VehicleArm_Busy() || !it_at_top() || !it_dm_fresh() ||
    fabsf(g_dm_can2_logical_position_deg-180.0f)>1.0f || !g_low_wheel_hold_ready)return;
 if(sc_forecast_run==g_source_cycle_run && sc_forecast_item==g_source_cycle_item+1U)return;
 for(i=1U;i<3U;i++)if(g_source_cycle_start_delay_ms[i]<g_source_cycle_start_delay_ms[region])region=i;
 slot=sc_plan[g_source_cycle_item][region].slot;
 if(!slot || slot>3U)return;
 if(!CarrierPwm_Write(500U+((slot-1U)*120U*2000U+135U)/270U)){
  SC_Fail(7U);return;
 }
 sc_forecast_run=g_source_cycle_run;sc_forecast_item=g_source_cycle_item+1U;
 g_source_forecast_region=region;g_source_forecast_eta_ms=g_source_cycle_start_delay_ms[region];
 g_source_forecast_yaw=sc_plan[g_source_cycle_item][region].yaw;
 g_source_forecast_extension=sc_plan[g_source_cycle_item][region].extension;
 g_source_forecast_prepared++;
}
static uint32_t SC_FirstGateValid(uint32_t now)
{
 return (sc_gate==1U || sc_gate==2U) && SC_ObservationValid(now) && sc_stop_age<=1500U &&
  (sc_gate==1U?sc_stable_ms>=SOURCE_FIRST_PICK_STABLE_MS:
   sc_rotation_mdeg>=5000U);
}
static void SC_Service(uint32_t now)
{
 uint32_t request=g_source_cycle_request;g_source_cycle_request=0U;
 if(request==9U && g_source_cycle_state && g_source_cycle_state!=8U &&
    g_source_cycle_state!=9U){SC_Fail(2U);return;}
 if(request==1U){
  if(g_source_cycle_state || g_it_state || Low_Busy() || SourceBodyStep_Busy() ||
    g_safety_fault || g_rtos_fault || g_can_ctrl_fault_latched || !g_safety_ready || g_can_test_result!=1U){g_source_cycle_rejected++;return;}
  sc_bound_batch=0U;
  g_source_cycle_run++;if(!g_source_cycle_run)g_source_cycle_run=1U;
  g_source_cycle_colors[0]=g_source_cycle_colors[1]=g_source_cycle_colors[2]=0U;
  g_source_cycle_started=now;g_source_cycle_state=1U;SC_Pose();
 }
 if(!g_source_cycle_state || g_source_cycle_state==8U || g_source_cycle_state==9U)return;
 if(g_safety_fault || g_rtos_fault || g_can_ctrl_fault_latched || g_it_state==9U ||
    g_low_state==9U || g_startup_axes_cause || g_lift_ruler_cause || g_dm_jog_first_fault ||
    g_source_body_step_reason || g_source_body_step_state==9U){SC_Fail(g_it_cause?g_it_cause:12U);return;}
 if(sc_beep_started && !g_source_cycle_beep_done && !Buzzer_IsBusy())g_source_cycle_beep_done=now;
 SC_PickBeep(now);
 if(g_source_cycle_state<=6U || g_source_cycle_state==7U)SC_WarmPlans();
 if(g_source_cycle_state==1U){
  static const uint32_t prep[5]={1U,2U,7U,6U,3U};
  /* 比赛任务的观察准备由区域调度完成，后续原料区不再进入调试回零链。 */
  if(sc_bound_batch)return;
  if(!sc_bound_batch && !SC_ScanTask())return;
  if(sc_pending){
   if(g_it_rejected){SC_Fail(g_it_rejected);return;}
   if(g_it_state!=2U || g_it_request || g_it_action!=prep[g_source_cycle_prep])return;
   sc_pending=0U;g_source_cycle_prep++;
  }
  if(g_source_cycle_prep>=5U){sc_stream_started=0U;g_source_cycle_state=2U;SC_Pose();return;}
  if(g_it_state==1U || g_it_request)return;
  if(sc_bound_batch && g_source_cycle_prep==0U && it_at_top()){g_source_cycle_prep++;return;}
  if(sc_bound_batch && g_source_cycle_prep==1U && StartupAxes_Holding() &&
     g_extension_home_reference_valid && g_extension_hold_confirmed){g_source_cycle_prep++;return;}
  g_it_carrier_auto_deg=-1.0f;
  if(g_source_cycle_prep==4U){g_it_axes=SPF_DM|SPF_EXT;g_it_dm_deg=180.0f;g_it_extension_mm=65.0f;}
  g_it_request=prep[g_source_cycle_prep];sc_pending=1U;return;
 }
 if(g_source_cycle_state==2U){
  int32_t right=g_source_cycle_right_milli_mm,forward=g_source_cycle_forward_milli_mm;
  uint32_t axis,distance;int32_t amount;
#if APP_ZONE2_MISSION_ENABLE
  if(sc_bound_batch){
   if(sc_stream_started && g_source_align_command_seq!=sc_step_sequence){
    sc_stream_started=0U;SC_Pose();return;
   }
   if(Pixel_TimeoutRelease(g_source_cycle_run)){
    sc_stream_started=0U;sc_target_ready=0U;g_source_cycle_state=5U;goto wheel_hold;
   }
   if(!SC_ObservationValid(now) || (v9_observation.legacy && now-sc_rx_tick+sc_frame_age>200U))return;
   if((v9_observation.legacy ? g_source_cycle_error_milli_mm<=10000U :
       sc_pixel_milli<=Pixel_XYTolerance(1U,0U)) && V9_HwtReady()){
    { /* 即使到站时已对准，也须使用真实停车后的新画面。 */
     const uint32_t observed_ms=sc_rx_tick-sc_frame_age;
     if(SourceBodyStep_Stream(g_source_cycle_run,g_source_cycle_pose,sc_frame,
        observed_ms,7U,0U,0.0f)!=2U)return;
     sc_stream_started=0U;
    }
    /* Keep this one accepted frame through wheel hold and asynchronous sound. */
    Pixel_Record(g_source_cycle_run,PX_LOCK,now);
    g_source_cycle_state=5U;
    if(g_chassis_auto_active)return;
    goto wheel_hold;
   }
   if(SourceBodyStep_StreamXY(g_source_cycle_run,g_source_cycle_pose,sc_frame,
       sc_rx_tick-sc_frame_age,(float)right/1000.0f,(float)forward/1000.0f)){
    if(!sc_stream_started)sc_step_sequence=g_source_align_command_seq;
    sc_stream_started=1U;g_source_cycle_body_steps++;
   }
   return;
  }
#endif
  if(!SC_ObservationValid(now))return;
  if(g_source_cycle_error_milli_mm<=5000U){
   SC_Pose();
   if(g_source_align_chain_active){g_source_body_step_request=7U;g_source_cycle_state=4U;}
   else g_source_cycle_state=5U;
   return;
  }
  axis=labs((long)right)>=labs((long)forward)?0U:1U;amount=axis?forward:right;
  distance=labs((long)amount)>=20000L?20U:(uint32_t)((labs((long)amount)+500L)/1000L);if(distance<1U)distance=1U;
  g_source_align_direction=axis?(amount>0?0U:3U):(amount>0?2U:1U);
  g_source_align_distance_mm=(float)distance;sc_step_sequence=g_source_align_command_seq;
  SC_Pose();g_source_body_step_request=2U;g_source_cycle_state=3U;g_source_cycle_body_steps++;return;
 }
 if(g_source_cycle_state==3U){
  if(g_source_align_command_seq==sc_step_sequence || g_source_body_step_state!=3U || g_chassis_auto_active)return;
  /* Existing SourceBodyStep marks state3 only after four-wheel STOP15. */
  g_source_cycle_state=2U;SC_Pose();return;
 }
 if(g_source_cycle_state==4U){
  if(g_source_body_step_request || g_source_align_chain_active)return;
  g_source_cycle_state=5U;return;
 }
#if APP_ZONE2_MISSION_ENABLE
wheel_hold:
#endif
 if(g_source_cycle_state==5U){
  if(!g_low_wheel_hold_ready){if(!g_low_wheel_hold_request && !g_low_wheel_hold_stage)g_low_wheel_hold_request=1U;
   if(g_low_wheel_hold_stage==99U)SC_Fail(12U);return;}
  if(!sc_beep_started){Buzzer_StartTimed(2U,80U,80U);sc_beep_started=1U;
   g_source_cycle_beeps=2U;g_source_cycle_beep_started=now;}
  g_source_cycle_state=6U;
  /* A combined OP3 is also the first stopped pickup observation. */
  now=(uint32_t)xTaskGetTickCount();
  if(!sc_bound_batch || g_source_cycle_item || !sc_target_ready || !SC_FirstGateValid(now)){
   SC_Pose();return;
  }
 }
 if(g_source_cycle_state==6U){
  uint32_t i,region=0U,color;
#if APP_ZONE2_MISSION_ENABLE && !APP_MOTOR_OFFLINE_ONLY
  if(!SC_SideRetryFrameUsable())return;
#endif
  if(g_it_state!=2U || g_low_request || Low_Busy())return;
  color=g_source_cycle_colors[g_source_cycle_item];
  SC_PrepareForecast();if(g_source_cycle_state==9U)return;
  if(!SC_ObservationValid(now) || !sc_continuous || !sc_target_ready)return;
  if(g_source_cycle_item==0U){
   if(!SC_FirstGateValid(now))return;
   g_source_first_gate=sc_gate;g_source_first_stop_age=sc_stop_age;g_source_rotation_mdeg=sc_rotation_mdeg;
  }
  if(sc_target_color!=color)return;
  for(i=1U;i<3U;i++)if(g_source_cycle_start_delay_ms[i]<g_source_cycle_start_delay_ms[region])region=i;
  for(i=0U;i<3U;i++)if(sc_colors[i]){
   uint32_t j,match=0U;
   for(j=g_source_cycle_item;j<3U;j++)if(g_source_cycle_colors[j]==sc_colors[i])match++;
   if(match!=1U)return;
   for(j=0U;j<i;j++)if(sc_colors[j]==sc_colors[i])return;
  }
  if(!g_source_plan_ready || sc_plan_run!=g_source_cycle_run ||
     sc_plan_item!=g_source_cycle_item || sc_plan[g_source_cycle_item][region].color!=color)return;
#if APP_ZONE2_MISSION_ENABLE && !APP_MOTOR_OFFLINE_ONLY
  if(sc_bound_batch && sc_side_offset!=(region<2U)){
   const uint32_t side=SC_SidePlan(sc_side_offset);
   if(side==APP_SOURCE_SIDE_REJECT){SC_Fail(21U);return;}
   if(side==APP_SOURCE_SIDE_TRANSIENT){SC_SideRetryRemember(now);return;}
  }
#endif
  g_low_sequence=g_low_accepted_sequence+1U;if(!g_low_sequence)g_low_sequence=1U;
  g_low_slot=sc_plan[g_source_cycle_item][region].slot;g_low_color=color;g_low_region=region;
  g_low_target_yaw=sc_plan[g_source_cycle_item][region].yaw;
  g_low_target_extension_mm=sc_plan[g_source_cycle_item][region].extension;
#if APP_ZONE2_MISSION_ENABLE && !APP_MOTOR_OFFLINE_ONLY
  /* Keep the V5 visual arm target. Per-item chassis side offsets are disabled. */
#endif
  g_source_plan_hits++;
  g_low_pose_version=g_low_scene_id=1U;g_low_confirm_pose_sequence=g_low_sequence;
  g_low_confirm_frame_cycle=sc_frame;sc_pending=g_low_sequence;
  g_source_cycle_planned_region=region;g_source_cycle_due_tick=now; /* A stopped candidate commits an immediate start. */
  g_source_cycle_scheduled=1U;
  /* MCU owns the future start. No host timer or later image can issue it. */
  g_source_cycle_state=7U;SC_Pose(); /* Fall through: start in this CAN service. */
 }
 if(g_source_cycle_state==7U){
  if(g_source_cycle_scheduled){
   if((int32_t)(now-g_source_cycle_due_tick)<0)return;
   g_source_cycle_scheduled=0U;
   if(!Low_TryStartForPiece(now,sc_bound_batch?g_source_cycle_item+1U:0U)){
#if APP_ZONE2_MISSION_ENABLE && !APP_MOTOR_OFFLINE_ONLY
    SC_SideDiscardPlan();
#endif
    g_source_cycle_rejected++;g_source_cycle_state=6U;SC_Pose();return;
   }
#if APP_ZONE2_MISSION_ENABLE
  if(sc_bound_batch)Pixel_Record(g_source_cycle_run,PX_ARM,now);
#endif
   if(g_low_state==1U){g_source_cycle_pick_beep_pending++;SC_PickBeep(now);}
   g_source_cycle_start_lag_ms=(uint32_t)xTaskGetTickCount()-g_source_cycle_due_tick;return;
  }
  if(g_low_state!=2U || g_low_done_sequence!=sc_pending)return;
#if APP_ZONE2_MISSION_ENABLE
  if(sc_bound_batch && !RegionDispatch_SourceDepartureCommitted()){
   uint8_t item=(uint8_t)g_source_cycle_item,color=(uint8_t)g_source_cycle_colors[item];
   if(!AppZone2_StationConfirm(g_source_cycle_run,item,APP_ZONE2_SOURCE_GRIP,color,0U) ||
      !AppZone2_StationConfirm(g_source_cycle_run,item,APP_ZONE2_SOURCE_SLOT,color,0U)){
    SC_Fail(12U);return;
   }
  }
#endif
  g_source_cycle_piece_ms[g_source_cycle_item]=g_low_elapsed_ms;
  g_source_cycle_grip_command_ms[g_source_cycle_item]=g_low_grip_command_ms;g_source_cycle_item++;
  g_source_plan_ready=0U;SC_WarmPlans();
  if(g_source_cycle_item==3U){
   if(sc_bound_batch && !RegionDispatch_SourceDepartureCommitted()){
    sc_transport=0U;g_source_cycle_state=10U;SC_Pose();return;
   }
   g_source_cycle_done=now;g_source_cycle_state=8U;SC_Pose();return;
  }
  g_source_cycle_state=6U;SC_Pose();return;
 }
 if(g_source_cycle_state==10U){
  if(g_it_request)return;
  if(g_it_rejected){SC_Fail(g_it_rejected);return;}
  if(sc_transport && g_it_state!=2U)return;
  switch(sc_transport){
  case 0U:
   if(!it_at_top())g_it_request=4U;
   break;
  case 1U:
   if(!it_at_top()){SC_Fail(12U);return;}
   g_it_axes=SPF_EXT;g_it_extension_mm=0.0f;g_it_request=3U;
   break;
  case 2U:
   g_it_axes=SPF_DM;g_it_dm_deg=0.0f;g_it_request=3U;
   break;
  default:
   g_source_cycle_done=now;g_source_cycle_state=8U;SC_Pose();return;
  }
  sc_transport++;
 }
}

/* Give an on-time new frame the normal checks before closing the retry window. */
static void SourceCycle_Service(uint32_t now)
{
 SC_Service(now);
#if APP_ZONE2_MISSION_ENABLE && !APP_MOTOR_OFFLINE_ONLY
 if(g_source_cycle_state==6U && SC_SideRetryExpired(now))SC_Fail(21U);
#endif
}
