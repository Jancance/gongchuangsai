/* Apparent line tilt grows with positive CCW chassis motion on this camera.
 * Hold the measured reference across R2 frames using HWT increments. */
static struct {uint32_t ticket,pose,confirmed;float target;} ring_ref;
static uint32_t RingStation(void)
{
 return s_mission.station.kind==APP_ZONE2_ROUGH || s_mission.station.kind==APP_ZONE2_STORAGE_BASE ||
        s_mission.station.kind==APP_ZONE2_STORAGE_STACK;
}
uint32_t V9_RingObserve(V9Speed *s,uint32_t stage,uint32_t now)
{
 /* Full-field search supersedes any previous fine tracking, even on a miss. */
 if(stage!=2U)ring_ref.confirmed=0U;
 if(!RingStation() || s->run!=s_mission.station.ticket || !s->valid ||
    s_station_incoming || !pixel_started || pixel_due(now) ||
    !station_observation_fresh(s->stamp,now)){
  s->valid=s->lock=0U;return 0U;
 }
 if(stage==1U){
  ring_ref.ticket=s->run;ring_ref.pose=s->pose;
  ring_ref.target=remainderf(s_live_map_heading_deg-(float)s->yaw*.001f,360.0f);
  ring_ref.confirmed=abs(s->yaw)<=1000 &&
      abs(s->ex)<=APP_ZONE2_RING_COARSE_XY_TOL_MPX &&
      abs(s->ey)<=APP_ZONE2_RING_COARSE_XY_TOL_MPX;
 }
 if(stage!=2U || !ring_ref.confirmed || s->run!=ring_ref.ticket || s->pose!=ring_ref.pose){
  s->lock=0U;
  s->valid=2U;
  if(stage==2U){s->valid=0U;return 1U;}
 }
 return 0U;
}
static float RingHeadingError(float live)
{
 if(!RingStation())return remainderf(s_station_body.nominal_yaw-live,360.0f);
 if(ring_ref.ticket!=s_mission.station.ticket || ring_ref.pose!=v9_observation.pose ||
    !v9_observation.valid || !v9_observation.stage || v9_cancel ||
    (v9_observation.stage==2U && !ring_ref.confirmed) ||
    now_ms()-v9_observation.stamp>APP_ZONE2_XY_VISION_AGE_MS)return 0.0f;
 return remainderf(ring_ref.target-live,360.0f);
}
static uint32_t RingConfirmed(void)
{
 return ring_ref.confirmed && ring_ref.ticket==s_mission.station.ticket &&
      ring_ref.pose==v9_observation.pose && v9_observation.stage==2U;
}
