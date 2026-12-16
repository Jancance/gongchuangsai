/* State changes are serialized in the display task. Only PC13 locks the map. */
#include "v9.h"
#include "usart.h"
#include "screen.h"
#include <stdlib.h>
#include <string.h>
#include <stdio.h>
#define V9_FIXED 0x50140UL
volatile uint32_t v9_committed,v9_revision,v9_locked;
V9Speed v9_observation;
volatile uint32_t v9_cancel;
static uint32_t v9_zone,v9_ready,v9_error,v9_pc_id,v9_last_query;
static uint16_t v9_x[25],v9_y[25];
volatile uint16_t v9_saved_x[25],v9_saved_y[25];
static uint8_t v9_order[25],v9_count;
static char v9_pc[324],v9_pi[276];
static volatile uint32_t v9_pc_ready,v9_pi_ready;
static radar_client_path_result_t v9_routes[8];
static uint32_t v9_cell(uint32_t x,uint32_t y){
 uint32_t r=y/480U,c=x/480U;return r*5U+((r&1U)?4U-c:c);
}
static int v9_col(int i){return (i/5)&1?4-i%5:i%5;}
static int v9_push(uint32_t x,uint32_t y){
 uint32_t i,id;
 if(x>=2400U||y>=2400U||v9_count>=25U)return 0;
 id=v9_cell(x,y);if(V9_FIXED&(1UL<<id))return 0;
 for(i=0;i<v9_count;++i)if(v9_order[i]==id)return 0;
 v9_order[v9_count++]=(uint8_t)id;v9_x[id]=(uint16_t)x;v9_y[id]=(uint16_t)y;return 1;
}
static int v9_line(char *p){
 char *end=strrchr(p,',');unsigned long sum;char *tail;
 if(!end||strlen(end+1)!=4U)return 0;
 sum=strtoul(end+1,&tail,16);
 if(*tail||sum!=boot_crc16((const uint8_t*)p,(uint32_t)(end+1-p)))return 0;
 *end=0;return 1;
}
static int v9_finish(char *p,int n,int cap){
 if(n<=0||n+7>cap)return 0;
 snprintf(p+n,7,"%04X\r\n",boot_crc16((const uint8_t*)p,(uint32_t)n));
 return n+6;
}
void V9_PcByte(uint8_t b){
 static unsigned n;
 if(v9_pc_ready)return;
 if(b=='~')n=0;
 if(!n&&b!='~')return;
 if(b=='\r')return;
 if(b=='\n'){v9_pc[n]=0;n=0;v9_pc_ready=1;return;}
 if(n<sizeof(v9_pc)-1)v9_pc[n++]=(char)b;else n=0;
}
int V9_MapByte(uint8_t b){
 static unsigned n;
 if(b=='~')n=0;
 if(!n&&b!='~')return 0;
 if(v9_pi_ready){n=0;return 0;}
 if(b=='\n'){v9_pi[n]=0;n=0;v9_pi_ready=1;}
 else if(b!='\r'){if(n<sizeof(v9_pi)-1)v9_pi[n++]=(char)b;else n=0;}
 return 1;
}
uint32_t V9_MapReady(uint32_t zone){
 return VEHICLE_RADAR_SCAN_ENABLE || (v9_ready && v9_revision && zone==v9_zone);
}
static void v9_commit(uint32_t id){
 uint32_t mask=0,i;
 for(i=0;i<v9_count;i++)mask|=1UL<<v9_order[i];
 taskENTER_CRITICAL();
 if(!v9_locked){
  v9_ready=0;v9_error=0;v9_zone=g_radar_zone_selected;v9_pc_id=id;
  for(i=0;i<v9_count;i++){
   uint8_t k=v9_order[i];v9_saved_x[k]=v9_x[k];v9_saved_y[k]=v9_y[k];
  }
  v9_committed=mask;if(!++v9_revision)++v9_revision;
  v9_last_query=0;
 }
 taskEXIT_CRITICAL();
}
static int v9_decode_paths(char *p){
 unsigned long gen,zone,layout,mask;
 int offset=0;
 uint32_t i;
 if(!v9_line(p)||sscanf(p,"~P9,%lu,%lu,%lu,%lu,%n",&gen,&zone,&layout,&mask,&offset)!=4||
    !offset||!gen||gen!=v9_revision||zone!=v9_zone||layout!=VEHICLE_MAP_VERSION||mask!=v9_committed)return 0;
 p+=offset;if(!strcmp(p,"!")){v9_error=1;return 0;}
 for(i=0;i<8;i++){
  Zone2NavLeg leg;
  radar_client_path_result_t *r=&v9_routes[i];
  uint32_t seen=V9_FIXED|mask;
  int prev=-1,last=-1;
  if(!Zone2NavPath_Leg((uint8_t)zone,i,&leg))return 0;
  memset(r,0,sizeof(*r));r->start=leg.start;r->goal=leg.goal;
  while(*p && *p!='.'){
   int id=*p++-'A',dir;
   if(id<0||id>24||(seen&(1UL<<id)))return 0;
   seen|=1UL<<id;
   if(prev<0){if(id!=leg.start)return 0;}
   else{
    if(abs(v9_col(id)-v9_col(prev))+abs(id/5-prev/5)!=1)return 0;
    dir=id/5==prev/5;
    if(last>=0&&dir!=last)r->waypoints[r->waypoint_count++]=(uint8_t)prev;
    last=dir;
   }
   prev=id;
  }
  if(prev!=leg.goal||*p!=(i<7?'.':0))return 0;
  r->waypoints[r->waypoint_count++]=leg.goal;
  if(i<7)p++;
 }
 return 1;
}
int V9_Path(uint8_t a,uint8_t b,radar_client_path_result_t *out){
 unsigned i;
 if(!v9_ready||!v9_locked)return 0;
 for(i=0;i<8;i++){
  const radar_client_path_result_t *r=&v9_routes[i];
  if(r->start==a&&r->goal==b){*out=*r;return 1;}
  if(a==14&&b==2&&r->start==2&&r->goal==14){
   int j;*out=*r;out->start=a;out->goal=b;
   for(j=0;j<r->waypoint_count-1;j++)out->waypoints[j]=r->waypoints[r->waypoint_count-2-j];
   out->waypoints[j]=b;return 1;
  }
 }
 return 0;
}
static int v9_submit_pc(void){
 char *p=v9_pc,*tail;unsigned long tag,x,y;int offset=0;
 uint32_t seen=V9_FIXED;
 if(v9_locked||!v9_line(p)||sscanf(p,"~M9,%lu%n",&tag,&offset)!=1||!tag||!offset)return 0;
 p+=offset;
 while(*p){
  if(*p++!=',')return 0;
  x=strtoul(p,&tail,10);if(tail==p||*tail!=':'||x>=2400)return 0;
  p=tail+1;y=strtoul(p,&tail,10);if(tail==p||y>=2400)return 0;
  if(seen&(1UL<<v9_cell(x,y)))return 0;
  seen|=1UL<<v9_cell(x,y);p=tail;
 }
 v9_count=0;p=v9_pc+offset;
 while(*p){x=strtoul(p+1,&tail,10);p=tail+1;y=strtoul(p,&tail,10);v9_push(x,y);p=tail;}
 v9_commit(tag);return 1;
}
static uint32_t v9_close,v9_redraw;
void V9_Service(void){
 char q[96];int n=0;uint32_t t=(uint32_t)xTaskGetTickCount();
 if(v9_pc_ready){
  if(v9_submit_pc()){v9_redraw=1;v9_close=1;}
  v9_pc_ready=0;
 }
 if(v9_pi_ready){
  if(!VEHICLE_RADAR_SCAN_ENABLE&&!v9_locked&&!v9_ready&&v9_decode_paths(v9_pi))v9_ready=1;
  v9_pi_ready=0;
 }
 if(v9_locked||!v9_revision)return;
 #if VEHICLE_RADAR_SCAN_ENABLE
 v9_ready=1;
#else
 if(!g_boot_app_init_done)return;
 if(v9_zone!=g_radar_zone_selected){v9_ready=0;v9_zone=g_radar_zone_selected;v9_error=0;}
 if(!v9_ready&&!v9_error&&v9_zone>=1&&v9_zone<=2&&t-v9_last_query>=250U){
  n=snprintf(q,sizeof(q),"~Q9,%lu,%lu,%lu,%lu,",v9_revision,v9_zone,(unsigned long)VEHICLE_MAP_VERSION,v9_committed);
  n=v9_finish(q,n,sizeof(q));
  taskENTER_CRITICAL();if(n&&USART6_VisionSend((uint8_t*)q,(uint16_t)n))v9_last_query=t;taskEXIT_CRITICAL();
 }
#endif
 (void)n;(void)q;(void)t;
}
