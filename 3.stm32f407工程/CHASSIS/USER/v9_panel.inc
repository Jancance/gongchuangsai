/* Touch coordinate packet 67 Xh Xl Yh Yl state ff ff ff. Render outside the ISR. */
#include "stm32f4xx.h"
static volatile uint8_t v9_uart[128],v9_head,v9_tail;
#include "v9_draw.inc"
static unsigned draw_index;
static uint32_t dirty;
static uint32_t v9_page,v9_painted,v9_drawn;
void UART4_IRQHandler(void){
 uint32_t s=UART4->SR;
 if(s&(USART_SR_RXNE|USART_SR_ORE|USART_SR_NE|USART_SR_FE|USART_SR_PE)){
  uint8_t d=(uint8_t)UART4->DR,next=(uint8_t)((v9_head+1U)&127U);
  if((s&USART_SR_RXNE)&&next!=v9_tail){v9_uart[v9_head]=d;v9_head=next;}
 }
}
static void v9_blank(void){
 Screen_SendCommand("sendxy=0");Screen_SendCommand("cls 65535");
 v9_page=0;v9_close=0;v9_count=0;
}
static void v9_touch(unsigned x,unsigned y){
 if(v9_locked||!v9_page||x>=480||y>=320)return;
 if(x<320){
  if(x>=10&&x<310&&y>=10&&y<310&&v9_push((x-10)*8+4,(309-y)*8+4))v9_close=0;
 }else if(y<107){
  v9_commit(0);v9_close=1;
 }else if(y<214){
  if(v9_count){
   --v9_count;dirty|=1UL<<v9_order[v9_count];
   if(v9_drawn>v9_count)v9_drawn=v9_count;
  }
  v9_close=0;
 }else v9_blank();
}
static void v9_read_touch(void){
 static uint8_t p[9],len;
 while(v9_tail!=v9_head){
  uint8_t b=v9_uart[v9_tail];v9_tail=(v9_tail+1U)&127U;
  if(!len&&b!=0x67)continue;
  p[len++]=b;
  if(len==9){
   len=0;
   if(!p[5]&&p[6]==255&&p[7]==255&&p[8]==255)
    v9_touch(p[1]*256U+p[2],p[3]*256U+p[4]);
  }
 }
}
static void v9_telemetry(void){
 static uint32_t prev,part;
 static AppMapPose map;
 static ChassisZone2CanStatus can;
 static char wire[158];
 int n;
 uint32_t t=now_ms();
 if(t-prev<50U)return;
 prev=t;
 if(part==0){
  n=snprintf(wire,sizeof(wire),"~A9,%lu,%u,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,",
     t,VEHICLE_RADAR_SCAN_ENABLE,v9_zone,v9_pc_id,v9_revision,v9_committed,
      
#if APP_ZONE2_RADAR_NAV_ENABLE
     s_schedule.map.occupied_mask,
#else
     0UL,
#endif
     v9_ready,v9_error,v9_locked,g_radar_zone_selected);
 }else if(part==1){
  AppOdometry_ReadMap(&map);
  n=snprintf(wire,sizeof(wire),"~T9,%lu,%ld,%ld,%ld,%ld,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,",
     t,(long)map.pose.x_mm,(long)map.pose.y_mm,(long)(100*s_live_map_heading_deg),(long)(100*g_hwt_yaw_deg),
     (unsigned long)s_schedule.leg,(unsigned long)s_mission.station.kind,(unsigned long)s_mission.station.batch,
     g_zone2_mission_trace.picks,g_zone2_mission_trace.places,g_zone2_first_fault_reason,
     g_zone2_first_fault_path_error,g_zone2_mission_trace.key_ms,(unsigned long)map.pose.valid,g_uart6_rx_errors,
     (unsigned long)g_zone2_phase);
 }else if(part==2){
  ChassisAuto_Zone2Read(&can);
  n=snprintf(wire,sizeof(wire),"~W9,%lu,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,",t,
   (long)v9_cmd[0],(long)v9_cmd[1],(long)v9_cmd[2],(long)v9_cmd[3],
   (long)can.wheel_decirpm[0],(long)can.wheel_decirpm[1],(long)can.wheel_decirpm[2],(long)can.wheel_decirpm[3]);
 }else if(part==4){
  static unsigned cursor;
  unsigned i,count=0;
  n=snprintf(wire,sizeof(wire),"~C9,%lu,%lu,",t,v9_revision);
  for(i=0;i<25&&count<10;i++){
   unsigned k=cursor;cursor=(cursor+1)%25;
   if(v9_committed&(1UL<<k)){
    n+=snprintf(wire+n,sizeof(wire)-n,"%u,%u,",v9_saved_x[k],v9_saved_y[k]);count++;
   }
  }
 }else{
  V9Speed s;
  taskENTER_CRITICAL();s=v9_observation;taskEXIT_CRITICAL();
  n=snprintf(wire,sizeof(wire),"~V9,%lu,%lu,%lu,%lu,%lu,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%lu,%lu,",t,
   s.mode,s.seq,s.valid,s.lock,s.cx,s.cy,s.ex,s.ey,s.yaw,s.vx,s.vy,s.w,t-s.stamp,s.hwt);
 }
 if(v9_finish(wire,n,sizeof(wire))){taskENTER_CRITICAL();if(USART1_SendString(wire))part=(part+1U)%(v9_committed?5U:4U);taskEXIT_CRITICAL();}
}
void V9_Screen(void){
 static char cmd[70];
 if(!v9_painted){
  NVIC_InitTypeDef irq;
  irq.NVIC_IRQChannel=UART4_IRQn;irq.NVIC_IRQChannelPreemptionPriority=10;
  irq.NVIC_IRQChannelSubPriority=0;irq.NVIC_IRQChannelCmd=ENABLE;
  NVIC_Init(&irq);(void)UART4->SR;(void)UART4->DR;
  USART_ITConfig(UART4,USART_IT_RXNE,ENABLE);
  Screen_SendCommand("page 0");Screen_SendCommand("vis 255,0");Screen_SendCommand("sendxy=1");
  v9_painted=v9_page=1;
 }
 v9_read_touch();V9_Service();v9_telemetry();
 if(!v9_page)return;
 if(v9_locked||(v9_close&&v9_ready)){v9_blank();return;}
 if(v9_redraw){draw_index=0;v9_drawn=0;v9_redraw=0;dirty=0;}
 if(draw_index<sizeof(v9_draw)/sizeof(*v9_draw)){
  if(Screen_SendCommand(v9_draw[draw_index])==SCREEN_OK)draw_index++;
  return;
 }
 if(dirty){
  unsigned k=0,j;
  while(!(dirty&(1UL<<k)))k++;
  dirty&=~(1UL<<k);
  for(j=0;j<v9_cell_size[k];j++)Screen_SendCommand(v9_draw[v9_cell_begin[k]+j]);
  v9_drawn=0;return;
 }
 if(v9_drawn<v9_count){
  uint8_t id=v9_order[v9_drawn++];
  snprintf(cmd,sizeof(cmd),"cirs %u,%u,6,63488",18+60*v9_col(id)+(v9_x[id]%480)*43/480,301-60*(id/5)-(v9_y[id]%480)*43/480);
  Screen_SendCommand(cmd);
 }
 if(v9_close&&v9_error){Screen_SendCommand("fill 322,101,154,5,63488");v9_close=0;}
}
