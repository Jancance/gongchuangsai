/* Isolated single-station adapter for the competition OX2 native pixel chain. */
#include "v9.h"
#include <stdlib.h>
extern volatile uint32_t g_low_wheel_hold_ready;
V9Speed v9_observation;
volatile uint32_t v9_cancel;
volatile TeachAlignment g_teach_alignment;
typedef struct {uint32_t ticket,result,locked_ms;int32_t du_mpx,dv_mpx;} TeachPixelTrace;
volatile TeachPixelTrace g_pixel_trace[1];
static uint32_t pixel_started,pixel_clock_ms;
static float pixel_turn;
static uint32_t pixel_due(uint32_t now)
{return pixel_started && !g_pixel_trace[0].result && now-pixel_clock_ms>=5000U;}
#include "ring102.inc"
void Pixel_Record(uint32_t ticket,uint32_t event,uint32_t now)
{
 if(ticket!=g_pixel_trace[0].ticket)return;
 if(event==PX_LOCK && g_teach_alignment.valid && g_teach_alignment.ticket==ticket){
  g_pixel_trace[0].du_mpx=g_teach_alignment.du;g_pixel_trace[0].dv_mpx=g_teach_alignment.dv;
  g_pixel_trace[0].locked_ms=now;g_pixel_trace[0].result=1U;
 }
}
uint32_t TeachLockResult(uint32_t ticket)
{return ticket==g_pixel_trace[0].ticket?g_pixel_trace[0].result:0U;}
uint32_t TeachPixelExpired(uint32_t ticket)
{
 if(ticket!=g_pixel_trace[0].ticket)return 1U;
 if(pixel_due(now_ms())){g_pixel_trace[0].result=2U;return 1U;}
 return g_pixel_trace[0].result==2U;
}
uint32_t V9_HwtReady(void)
{
 AppHeadingSource h;
 return App_HeadingSourceRead(&h) && h.healthy &&
  App_HeadingFrameAge(&h,now_ms(),1U)<=ZONE2_POSE_MS &&
  App_HeadingFrameAge(&h,now_ms(),2U)<=ZONE2_POSE_MS &&
  RingConfirmed() && fabsf(RingHeadingError(s_live_map_heading_deg))<=1.0f;
}
uint32_t TeachBodyHeld(uint32_t ticket)
{
 AppMapPose map;AppHeadingSource h;
 AppOdometry_ReadMap(&map);
 return g_teach_alignment.valid && g_teach_alignment.ticket==ticket &&
  TeachLockResult(ticket)==1U && g_low_wheel_hold_ready &&
  App_HeadingSourceRead(&h) && h.healthy &&
  App_HeadingFrameAge(&h,now_ms(),1U)<=ZONE2_POSE_MS &&
  App_HeadingFrameAge(&h,now_ms(),2U)<=ZONE2_POSE_MS &&
  map.pose.valid && !map.pose.continuity_lost && !map.pose.reasons &&
  now_ms()-map.pose.sample_ms<=ZONE2_POSE_MS &&
  hypotf(map.pose.x_mm-g_teach_alignment.map_x,map.pose.y_mm-g_teach_alignment.map_y)<=2.0f &&
  fabsf(remainderf(h.yaw_deg-g_teach_alignment.raw_hwt,360.0f))<=1.0f &&
  fabsf(h.rate_dps)<=s_config.stop_omega_deg_s;
}
