static V9Speed v9_active;
static uint32_t V9_Commands(const FusionObservation *pose,ChassisMotorCommand commands[4],
 uint32_t *at,uint16_t limit){
 const float a=pose->heading_deg*ZONE2_DEG_TO_RAD,c=cosf(a),s=sinf(a);
 const float horizon=s_mission.station.kind==APP_ZONE2_STORAGE_STACK?.5f:.16f;
 float turn=(float)v9_active.w*.001f;
 float x=(float)v9_active.vx*.001f,y=(float)v9_active.vy*.001f;
 float peak=0;
 uint32_t i;
 ChassisBodyVelocity body;
 ChassisWheelSpeeds wheels;
 FusionPoint q;
 if(v9_cancel||!v9_active.valid||v9_active.run!=s_mission.station.ticket||
    v9_active.mode!=s_mission.station.kind||!station_observation_fresh(v9_active.stamp,now_ms()))return 0;
 if(v9_active.hwt){
  const float e=remainderf(s_station_body.nominal_yaw-s_live_map_heading_deg,360.0f);
  turn=fabsf(e)<=1.0f?0:fmaxf(-8,fminf(8,2*e));
 }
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
 if(!station_step_clear(pose->position,q,pose->heading_deg,pose->heading_deg+turn*horizon,STATION_SWEEP_RESERVE_MM))return 0;
 s_station_body.target=q;s_station_body.target_yaw=pose->heading_deg+turn*horizon;
 return 1;
}

/* Inspect the last received identity, but only drive an admitted, matching sample.
 * A superseded request cannot resurrect velocity after a cancellation.
 * Do not refresh the acquisition timestamp when a CAN batch repeats. */
volatile uint32_t v901_wait_batches,v901_drive_batches,v901_refused,v901_last_seq;
static uint32_t V901_Batch(const FusionObservation *pose,ChassisMotorCommand commands[4],
 uint16_t limit){
 uint32_t at=0,wait;
 taskENTER_CRITICAL();
 wait=v9_cancel || !v9_observation.valid || !v9_active.valid ||
      v9_active.run!=s_mission.station.ticket || v9_active.mode!=s_mission.station.kind ||
      v9_observation.run!=v9_active.run || v9_observation.mode!=v9_active.mode ||
      v9_observation.pose!=v9_active.pose || v9_observation.seq!=v9_active.seq ||
      v9_observation.stamp!=v9_active.stamp;
 taskEXIT_CRITICAL();
 v901_last_seq=v9_active.seq;
 if(!wait && station_observation_fresh(v9_active.stamp,now_ms())){
  if(V9_Commands(pose,commands,&at,limit)){
   if(!at){v901_drive_batches++;return 1;}
  }else if(!v9_cancel && station_observation_fresh(v9_active.stamp,now_ms())){
   v901_refused++;return 0;
  }
 }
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
