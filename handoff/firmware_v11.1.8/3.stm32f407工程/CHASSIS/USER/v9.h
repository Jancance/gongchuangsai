#ifndef V9_H
#define V9_H
#include <stdint.h>
#include "app_config.h"
#if APP_ZONE2_MISSION_ENABLE
#include "radar_client.h"
typedef struct {
 uint32_t run,pose,seq,mode,stamp,valid,hwt,lock;
 int32_t vx,vy,w,ex,ey,yaw,cx,cy;
 uint32_t stage,legacy;
} V9Speed;
extern V9Speed v9_observation;
extern volatile uint32_t v9_cancel;
void V9_PcByte(uint8_t b);
void V9_Service(void);
uint32_t V9_RingObserve(V9Speed *s,uint32_t stage,uint32_t now);
uint32_t V9_HwtReady(void);
uint32_t Pixel_TimeoutRelease(uint32_t ticket);
void Pixel_Record(uint32_t ticket,uint32_t event,uint32_t tick);
enum {PX_RX,PX_VALID,PX_MOVE,PX_LOCK,PX_ARM,PX_LIMIT};
void V9_Screen(void);
int V9_MapByte(uint8_t b);
int V9_Path(uint8_t a,uint8_t b,radar_client_path_result_t *out);
uint32_t V9_MapReady(uint32_t zone);
extern volatile uint32_t v9_committed,v9_revision,v9_locked;
#endif
#endif
