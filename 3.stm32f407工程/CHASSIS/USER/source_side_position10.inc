/* Called only by the existing CAN task. One bus transaction per shift step. */
enum { SC_SIDE_IDLE, SC_SIDE_BASE, SC_SIDE_STAGE,
       SC_SIDE_START, SC_SIDE_STATUS, SC_SIDE_POSITION };
static uint32_t sc_side_offset;
volatile uint32_t g_source_side_phase,g_source_side_wheel,g_source_side_reverse;
volatile uint32_t g_source_side_fault_phase,g_source_side_start_ms;
static uint32_t sc_side_begin;
static int64_t sc_side_origin[4];

static void SC_SideAbort(void)
{
 sc_side_offset=0U;
 if(g_source_side_phase!=SC_SIDE_IDLE){
  g_source_side_fault_phase=g_source_side_phase;
  CAN1_SourceSideAbort();
  g_source_side_phase=SC_SIDE_IDLE;
 }
}

static uint32_t SC_SideMove(uint32_t reverse)
{
 CanRxMsg reply;
 uint8_t sign,address;
 uint32_t counts,phase=g_source_side_phase;
 int64_t current,delta,target;
 const uint32_t now=(uint32_t)xTaskGetTickCount();
 if(!it_platform() || !SingleTeach_ReferencesReady() || g_chassis_auto_active ||
    g_chassis_auto_request || VehicleArm_Busy() || SourceBodyStep_Busy() ||
    SourceBodyStep_WheelWindow() || g_source_cycle_request==9U ||
    g_low_request==9U || g_it_request==9U)goto fault;
 if(phase==SC_SIDE_IDLE){
  if(!it_at_top() || !AppZone2_SourceSideClear(g_source_cycle_run,reverse))goto fault;
  sc_side_begin=now;g_source_side_reverse=reverse;
  g_source_side_wheel=0U;g_source_side_phase=SC_SIDE_BASE;
  return 0U;
 }
 if(now-sc_side_begin>=2000U || reverse!=g_source_side_reverse)goto fault;
 address=(uint8_t)(g_source_side_wheel+1U);
 switch(phase){
 case SC_SIDE_BASE:
  if(CAN1_ReadPosition(address,&reply,&sign,&counts)!=1U)goto fault;
  sc_side_origin[address-1U]=sign?-(int64_t)counts:(int64_t)counts;
  if(++g_source_side_wheel==4U){g_source_side_wheel=0U;g_source_side_phase=SC_SIDE_STAGE;}
  break;
 case SC_SIDE_STAGE:
  if(CAN1_SourceSideStage(address,(uint8_t)reverse,&reply)!=1U)goto fault;
  if(++g_source_side_wheel==4U){g_source_side_wheel=0U;g_source_side_phase=SC_SIDE_START;}
  break;
 case SC_SIDE_START:
  if(CAN1_SourceSideStart()!=1U)goto fault;
  g_source_side_start_ms=(uint32_t)xTaskGetTickCount();
  g_source_side_phase=SC_SIDE_STATUS;
  break;
 case SC_SIDE_STATUS:
  if(CAN1_ReadStatus(address,&reply)!=1U || (reply.Data[1]&0x0dU)!=1U)goto fault;
  if(reply.Data[1]&2U)g_source_side_phase=SC_SIDE_POSITION;
  break;
 case SC_SIDE_POSITION:
  if(CAN1_ReadPosition(address,&reply,&sign,&counts)!=1U)goto fault;
  current=sign?-(int64_t)counts:(int64_t)counts;
  /* 198 command pulses = about 4055 encoder counts. Allow 0.5 mm at the rim. */
  target=((address<=2U)^reverse)?-4055:4055;
  delta=current-sc_side_origin[address-1U]-target;
  if(delta<-136 || delta>136){
   g_source_side_phase=SC_SIDE_STATUS;
  }else if(++g_source_side_wheel==4U){
   g_source_side_phase=SC_SIDE_IDLE;
   return 1U;
  }else g_source_side_phase=SC_SIDE_STATUS;
  break;
 default:goto fault;
 }
 return 0U;
fault:
 SC_SideAbort();
 return 2U;
}
