/* Local fixture only. All transactions run in the existing arm CAN owner. */
typedef struct {float yaw_deg,x_deg,z_deg,x_mm,depth;uint32_t tick;} RoughPoint;
volatile RoughPoint g_rough_live,g_rough_point[3];
volatile uint32_t g_rough_request,g_rough_state,g_rough_fault,g_rough_mask;
volatile int32_t g_rough_residual[3];
volatile uint32_t g_rough_frames;
/* 1 kHz ticks. Zero = event not observed. Rows in execution order. */
volatile uint32_t g_rough_time[3][11];
static void RoughMark(uint32_t event,uint32_t tick)
{
 uint32_t i=g_stage3_item;
 if(i<3U && event<11U && !g_rough_time[i][event])g_rough_time[i][event]=tick;
}
static uint32_t RoughStable(uint32_t now)
{
 static uint32_t pose,seq,tick;
 int32_t r=g_stage3_right_um,f=g_stage3_forward_um,a=g_stage3_error_yaw_mdeg;
 if(pose==g_stage3_pose && seq==s3_seq)return 0U;
 if(pose!=g_stage3_pose || now-tick>160U || seq+1U!=s3_seq ||
    fabsf((float)r-g_rough_residual[0])>2000 || fabsf((float)f-g_rough_residual[1])>2000 ||
    fabsf((float)a-g_rough_residual[2])>500)g_rough_frames=0U;
 pose=g_stage3_pose;seq=s3_seq;tick=now;
 g_rough_residual[0]=r;g_rough_residual[1]=f;g_rough_residual[2]=a;
 return ++g_rough_frames>=3U;
}
static uint32_t RoughTeachSide(void)
{return ROUGH_TEACH && s3_module_run && s3_cycle_mode==1U &&
 g_stage3_item>0U && g_stage3_item<3U;}

#if !APP_MOTOR_OFFLINE_ONLY
static uint32_t rough_cycle,rough_tick,rough_count,rough_start;
static RoughPoint rough_first;
static uint32_t RoughFail(uint32_t fault)
{
 if(!g_rough_fault)g_rough_fault=fault;
 g_rough_state=9U;g_dm_jog_request=3U;S3_Fail(12U);return 1U;
}
static uint32_t RoughFlags(uint8_t id,uint32_t on)
{return VSP_Query(id,0x3a,3U) && (s_rx.Data[1]&9U)==on;}
volatile uint32_t g_rough_enabled,g_rough_x_scale,g_rough_precheck_detail;
static uint32_t RoughStop(void)
{
 return g_rough_request==9U || Stage3_FastTransferStopPending() || !it_platform() ||
  !g_low_wheel_hold_ready || !g_can_guard_ready || !g_vm_test_request ||
  !StartupAxes_Holding() || g_startup_axes_cause || g_lift_ruler_cause ||
  g_dm_jog_first_fault || SourceBodyStep_Busy() || g_source_body_step_request;
}
static uint32_t RoughTop(void)
{
 return g_lift_ruler_controller.top_valid && g_lift_ruler_controller.top_scale==s3_locked_top_scale &&
  (s3_locked_top_scale==10U || s3_locked_top_scale==100U) &&
  VSP_Position(5U,&vsp_axis[1]) &&
  fabsf(vsp_axis[1].current-(float)g_lift_ruler_controller.safe_position_raw/
        (float)s3_locked_top_scale)<=SOURCE_TOP_TOLERANCE_DEG && RoughFlags(5U,1U) &&
  VSP_Query(5U,0x35,5U) && !s_rx.Data[2] && !s_rx.Data[3];
}
static uint32_t RoughControl(uint8_t id,uint8_t on)
{
 uint8_t q[5]={0xf3,0xab,on,0,0x6b};
 if(RoughStop() || VehicleArm_Exchange(id,q,5U,3U,&s_rx)!=1U ||
    s_rx.Data[1]!=2U || !RoughFlags(id,on))return 0U;
 if(on)g_rough_enabled|=1U<<(id-5U);
 else g_rough_enabled&=~(1U<<(id-5U));
 return 1U;
}
static uint32_t RoughXScale(void)
{
 if(!VSP_Query(6U,0x1a,4U) || (s_rx.Data[2]&3U))return 0U;
 return (s_rx.Data[2]&0x80U)?100U:10U;
}
static uint32_t RoughReadPosition(uint8_t id,uint8_t command,uint32_t scale,float *deg)
{
 uint32_t raw;
 if((scale!=10U && scale!=100U) || !VSP_Query(id,command,7U) || s_rx.Data[1]>1U)return 0U;
 raw=((uint32_t)s_rx.Data[2]<<24)|((uint32_t)s_rx.Data[3]<<16)|((uint32_t)s_rx.Data[4]<<8)|s_rx.Data[5];
 *deg=(s_rx.Data[1]?-1.0f:1.0f)*(float)raw/(float)scale;
 return 1U;
}
static uint32_t RoughSample(RoughPoint *p)
{
 VSP_Axis a={0};
 uint32_t x_scale;
 if(!it_dm_fresh() || !s3_locked_top_scale)return 0U;
 x_scale=g_stage3_item==0U?RoughXScale():g_rough_x_scale;
 if(!RoughReadPosition(6U,0x36U,x_scale,&p->x_deg))return 0U;
 g_startup_extension_current_deg=p->x_deg;
 g_startup_extension_feedback_valid=1U;
 a.options=s3_locked_top_scale==100U?0x80U:0U;
 if(!VSP_Position(5U,&a) || !it_dm_fresh())return 0U;
 p->z_deg=a.current;p->yaw_deg=g_dm_can2_logical_position_deg;
 p->depth=(float)(a.position_raw-s3_locked_top_raw)*VEHICLE_LIFT_DOWN_SIGN*
    (3200.0f/(360.0f*(float)s3_locked_top_scale));
 p->x_mm=(p->x_deg-s3_locked_extension_home)*STARTUP_EXTENSION_EXTEND_SIGN*
    (3200.0f/360.0f)/VEHICLE_EXTENSION_PULSES_PER_MM;
 p->tick=(uint32_t)xTaskGetTickCount();g_rough_live=*p;return 1U;
}
static uint32_t RoughNear(const RoughPoint *a,const volatile RoughPoint *b)
{
 return fabsf(a->yaw_deg-b->yaw_deg)<=0.25f && fabsf(a->x_mm-b->x_mm)<=0.5f &&
  fabsf(a->depth-b->depth)<=0.5f*SOURCE_LIFT_PULSES_PER_MM;
}
static uint32_t RoughSync(uint8_t id,float deg,uint32_t scale)
{
 float goal;
 const uint8_t stop[4]={0xfe,0x98,0,0x6b};
 if(VehicleArm_Exchange(id,stop,4U,3U,&s_rx)!=1U || s_rx.Data[1]!=2U ||
    !RoughFlags(id,0U) || !RoughReadPosition(id,0x33U,scale,&goal))return 0U;
 return fabsf(goal-deg)<=1.0f;
}
static void RoughRead(uint32_t now)
{
 rough_cycle=g_dm_can2_read_cycle;rough_tick=now;g_dm_can2_read_request=2U;
}
/* 1 support, 2 disable, 3 drag, 4 capture, 5 saved, 6 restore,
 * 7 settling, 8 hands clear, 9 fault. A stale command cannot cross a state. */
static uint32_t RoughService(uint32_t now)
{
 uint32_t cmd=g_rough_request,state=g_rough_state,ring;
 RoughPoint p;
 g_rough_request=0U;
 if(!state || state==9U)return 0U;
 if(!RoughTeachSide() || !Stage3_PositionChainActive() || g_stage3_phase!=11U ||
    g_stage3_locked_run!=g_stage3_run || !g_low_wheel_hold_ready || !it_platform() ||
    !g_can_guard_ready || !g_vm_test_request || !StartupAxes_Holding() || g_startup_axes_cause ||
    g_lift_ruler_cause || g_dm_jog_first_fault || SourceBodyStep_Busy() || g_source_body_step_request ||
    g_it_request || g_stage3_request || g_it_state!=2U || VehicleSourceParallel_Owns() ||
    Stage3_FastTransferStopPending() || cmd==9U)return RoughFail(1U);
 ring=s3_positions[g_stage3_item]-1U;
 if(ring!=0U && ring!=2U)return RoughFail(2U);
 if(state==1U){
  if(cmd!=1U)return 1U;
  g_rough_x_scale=0U;g_rough_precheck_detail=0U;
  if(!RoughTop())g_rough_precheck_detail=1U;
  else if(!g_dm_posvel_holding || !it_dm_fresh())g_rough_precheck_detail=2U;
  else if(!SingleTeach_ReferencesReady())g_rough_precheck_detail=3U;
  else{
   g_rough_x_scale=RoughXScale();
   if(!g_rough_x_scale)g_rough_precheck_detail=4U;
   else if(!RoughFlags(5U,1U))g_rough_precheck_detail=5U;
   else if(!RoughFlags(6U,1U))g_rough_precheck_detail=6U;
  }
  if(g_rough_precheck_detail)return RoughFail(3U);
  g_rough_enabled=3U;rough_start=now;g_rough_state=2U;g_dm_jog_request=3U;return 1U;
 }
 if(state==2U){
  if(now-rough_start>500U || g_dm_jog_stop_result==2U)return RoughFail(4U);
  if(g_dm_jog_state!=8U || g_dm_jog_result!=2U || g_dm_jog_stop_result!=1U)return 1U;
  if(!it_dm_fresh() || g_dm_can2_motor_state || g_dm_posvel_holding ||
     !RoughControl(6U,0U) || !RoughControl(5U,0U))return RoughFail(5U);
  g_extension_hold_confirmed=0U;g_rough_state=3U;RoughRead(now);return 1U;
 }
 if(state<=6U){
  if((state==3U && cmd==2U) || (state==5U && cmd==3U)){
   rough_count=0U;g_rough_state=state+1U;
  }
  if(now-rough_tick>300U || g_dm_can2_state==5U)return RoughFail(6U);
  if(g_dm_can2_read_cycle==rough_cycle || g_dm_can2_state!=4U)return 1U;
  if(g_dm_can2_motor_state || !RoughFlags(5U,0U) || !RoughFlags(6U,0U) ||
     !RoughSample(&p))return RoughFail(7U);
  if(state==4U || state==6U){
   if(!(p.yaw_deg>=0 && p.yaw_deg<=270 && p.x_mm>=0 && p.x_mm<=170 &&
        p.depth>=3200 && p.depth<=SPF_STAGE3_MAX_LIFT_PULSES) ||
        fabsf(g_dm_can2_velocity_rad_s)>0.035f ||
        (rough_count && !RoughNear(&p,&rough_first))){
    if(state==6U)return RoughFail(8U);
    g_rough_state=3U;
   }else{
    if(!rough_count)rough_first=p;
    if(++rough_count>=3U){
     if(state==4U){
      g_rough_point[ring]=p;g_rough_mask|=1U<<ring;g_rough_state=5U;
     }else{
      if(!RoughNear(&p,&g_rough_point[ring]) || RoughXScale()!=g_rough_x_scale ||
         !RoughSync(6U,p.x_deg,g_rough_x_scale) || !RoughSync(5U,p.z_deg,s3_locked_top_scale))
       return RoughFail(10U);
      if(RoughStop() || !RoughSample(&p) || !RoughNear(&p,&g_rough_point[ring]) ||
         !RoughControl(5U,1U) || !RoughControl(6U,1U) || RoughStop())return RoughFail(11U);
      StartupAxes_SetExtensionHoldTarget(p.x_deg);
      g_extension_hold_confirmed=1U;g_rough_state=7U;rough_start=now;
      g_dm_point_enable=1U;g_dm_jog_request=7U;return 1U;
     }
    }
   }
  }
  RoughRead(now);return 1U;
 }
 if(state==7U && now-rough_start>3000U)return RoughFail(12U);
 if(!g_dm_posvel_holding || g_dm_jog_state!=7U || g_dm_can2_motor_state!=1U){
  if(state==8U)return RoughFail(13U);
  return 1U;
 }
 if(!RoughFlags(5U,1U) || !RoughFlags(6U,1U) || !RoughSample(&p) ||
    !RoughNear(&p,&g_rough_point[ring]))return RoughFail(14U);
 if(state==7U){g_rough_state=8U;return 1U;}
 if(cmd==4U){
  s3_x[ring]=p.x_mm;s3_yaw[ring]=p.yaw_deg;s3_depth[ring]=p.depth;
  RoughMark(7U,now);g_it_dm_deg=p.yaw_deg;g_rough_state=0U;return 0U;
 }
 return 1U;
}
#endif
