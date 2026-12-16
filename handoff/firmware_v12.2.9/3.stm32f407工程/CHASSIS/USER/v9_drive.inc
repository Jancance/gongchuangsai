static V9Speed v9_active;
static uint32_t Pixel_Mix(const FusionObservation *pose,ChassisMotorCommand commands[4],
 uint32_t *at,uint16_t limit,float x,float y,float turn){
 const float a=pose->heading_deg*ZONE2_DEG_TO_RAD,c=cosf(a),s=sinf(a);
 const float horizon=s_mission.station.kind==APP_ZONE2_STORAGE_STACK?.5f:.16f;
 float peak=0;
 uint32_t i;
 ChassisBodyVelocity body;
 ChassisWheelSpeeds wheels;
 FusionPoint q;
 *at=x==0&&y==0&&turn==0;
 if(*at)return 1;
 body=(ChassisBodyVelocity){x,y,turn*ZONE2_DEG_TO_RAD};
 if(!Chassis_Inverse(&g_chassis_geometry,&body,(float)limit,&wheels,0))return 0;
 for(i=0;i<4;i++)peak=fmaxf(peak,fabsf(wheels.rpm[i]));
 if(peak>0 && peak<1.0f/ZDT_EMM_RPM_TO_RAW)
   for(i=0;i<4;i++)wheels.rpm[i]/=peak*ZDT_EMM_RPM_TO_RAW;
 if(!Chassis_EncodeEmm(&wheels,limit,commands))return 0;
 for(i=0;i<4;i++)wheels.rpm[i]=(commands[i].direction==g_chassis_forward_direction[i]?1.0f:-1.0f)
       *commands[i].speed_raw/ZDT_EMM_RPM_TO_RAW;
 if(!Chassis_Forward(&g_chassis_geometry,&wheels,&body))return 0;
 x=body.vx_mm_s;y=body.vy_mm_s;turn=body.wz_rad_s/ZONE2_DEG_TO_RAD;
 q=(FusionPoint){pose->position.x_mm+(x*c-y*s)*horizon,pose->position.y_mm+(x*s+y*c)*horizon};
 /* This mixer is used only by station vision. Keep the predicted sweep for diagnostics. */
 (void)station_clearance_blocks(pose->position,q,pose->heading_deg,
                                pose->heading_deg+turn*horizon,STATION_SWEEP_RESERVE_MM,1U);
 s_station_body.target=q;s_station_body.target_yaw=pose->heading_deg+turn*horizon;
 return 1;
}

/* Once per accepted observation. Never extend a stale sample or delay a zero/reversal. */
static V9Speed pixel_previous;
static int32_t Pixel_SmoothAxis(int32_t value,int32_t previous)
{
 if((value>0 && previous>0) || (value<0 && previous<0))
  return (3*value+previous)/4;
 return value;
}
/* XY belongs to a fresh, admitted observation only. HWT is independent. */
static uint32_t V9_Commands(const FusionObservation *pose,ChassisMotorCommand commands[4],
 uint32_t *at,uint16_t limit){
 uint32_t fresh;
 taskENTER_CRITICAL();
 fresh=!v9_cancel && v9_active.valid && v9_observation.valid &&
       v9_active.run==s_mission.station.ticket && v9_active.mode==s_mission.station.kind &&
       v9_observation.run==v9_active.run && v9_observation.mode==v9_active.mode &&
       v9_observation.pose==v9_active.pose && v9_observation.seq==v9_active.seq &&
       v9_observation.stamp==v9_active.stamp;
 taskEXIT_CRITICAL();
 fresh=fresh && station_observation_fresh(v9_active.stamp,now_ms());
 if(v9_active.legacy){
  float turn=(float)v9_active.w*.001f;
  if(v9_active.hwt)turn=pixel_turn;
  return Pixel_Mix(pose,commands,at,limit,fresh?v9_active.vx*.001f:0.0f,
                   fresh?v9_active.vy*.001f:0.0f,fresh?turn:0.0f);
 }
 if(!fresh)pixel_previous.valid=0U;
 else if(!pixel_previous.valid || pixel_previous.run!=v9_active.run ||
         pixel_previous.pose!=v9_active.pose || pixel_previous.mode!=v9_active.mode ||
         pixel_previous.seq!=v9_active.seq){
  if(pixel_previous.valid && pixel_previous.run==v9_active.run &&
     pixel_previous.pose==v9_active.pose && pixel_previous.mode==v9_active.mode &&
     v9_active.seq==pixel_previous.seq+1U &&
     station_observation_fresh(pixel_previous.stamp,now_ms())){
   v9_active.vx=Pixel_SmoothAxis(v9_active.vx,pixel_previous.vx);
   v9_active.vy=Pixel_SmoothAxis(v9_active.vy,pixel_previous.vy);
  }
  pixel_previous=v9_active;
 }
 s_station_body.source_yaw_correction=!fresh && pixel_turn!=0.0f;
 return Pixel_Mix(pose,commands,at,limit,fresh?v9_active.vx*.001f:0.0f,
                  fresh?v9_active.vy*.001f:0.0f,pixel_turn);
}
volatile uint32_t v901_wait_batches,v901_drive_batches,v901_refused,v901_last_seq;
static uint32_t V901_Batch(const FusionObservation *pose,ChassisMotorCommand commands[4],
 uint16_t limit){
 uint32_t at=0U;
 v901_last_seq=v9_active.seq;
 if(!V9_Commands(pose,commands,&at,limit)){v901_refused++;return 0U;}
 if(!at){v901_drive_batches++;return 1U;}
 /* Same slew, zero heartbeat, wheel feedback and stop supervision as before. */
 v901_wait_batches++;
 {
  uint32_t i;
  for(i=0;i<4;i++){
   commands[i].address=(uint8_t)(i+1U);
   commands[i].direction=g_chassis_forward_direction[i];
   commands[i].speed_raw=0;
  }
 }
 return 1;
}
