#ifndef V9_H
#define V9_H
#include <stdint.h>
#include "app_config.h"
#if APP_ZONE2_MISSION_ENABLE
typedef struct {
 uint32_t run,pose,seq,mode,stamp,valid,hwt,lock;
 int32_t vx,vy,w,ex,ey,yaw,cx,cy;
 uint32_t stage,legacy;
 uint32_t native_cx,native_cy,native_tx,native_ty;
} V9Speed;
extern V9Speed v9_observation;
extern volatile uint32_t v9_cancel;
enum {PX_RX,PX_VALID,PX_MOVE,PX_LOCK,PX_ARM,PX_LIMIT};
typedef struct {
 uint32_t valid,ticket,run,pose,sequence,observed_ms,locked_ms,calibration,firmware;
 uint32_t cx,cy,tx,ty;
 int32_t du,dv;
 float target_heading,map_heading,raw_hwt,heading_error,map_x,map_y;
 uint32_t hwt_angle_ms,hwt_rate_ms;
} TeachAlignment;
extern volatile TeachAlignment g_teach_alignment;
void Pixel_Record(uint32_t ticket,uint32_t event,uint32_t now);
uint32_t V9_RingObserve(V9Speed *s,uint32_t stage,uint32_t now);
uint32_t V9_HwtReady(void);
uint32_t TeachPixelExpired(uint32_t ticket);
uint32_t TeachPixelStream(uint32_t ticket,uint32_t pose,uint32_t frame,uint32_t observed_ms);
uint32_t TeachBodyHeld(uint32_t ticket);
uint32_t TeachLockResult(uint32_t ticket);
#endif
#endif
