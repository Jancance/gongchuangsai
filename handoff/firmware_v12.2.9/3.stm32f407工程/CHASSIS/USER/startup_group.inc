#include "lift_ruler_adapter.h"
extern volatile uint32_t g_vehicle_lift_reference_valid,g_vehicle_lift_feedback_valid;
extern volatile float g_vehicle_lift_current_deg;
/* 复用已验伸缩回零控制器，保留独立状态，再由本编排统一释放/取消。
 * 只有唯一CAN任务发总线命令；安全任务只发布停止并撤VM。
 */
#include "startup_pose.h"
extern volatile uint32_t g_dm_startup_go;
volatile uint32_t g_startup_group_go=0U,g_startup_group_pwm_result=0U;
#define g_startup_axes_state g_group_extension_state
#define g_startup_axes_cause g_group_extension_cause
#define g_startup_axes_vm_request g_group_extension_vm_request
#define StartupAxes_Holding GroupExtension_Holding
#define StartupAxes_NormalStopHold GroupExtension_NormalStopHold
#define StartupAxes_Begin GroupExtension_Begin
#define StartupAxes_Cancel GroupExtension_Cancel
#define StartupAxes_Safety GroupExtension_Safety
#define StartupAxes_Service GroupExtension_Service
#define StartupAxes_SetExtensionHoldTarget GroupExtension_SetHoldTarget
#include "extension_home_only.inc"
#undef g_startup_axes_state
#undef g_startup_axes_cause
#undef g_startup_axes_vm_request
#undef StartupAxes_Holding
#undef StartupAxes_NormalStopHold
#undef StartupAxes_Begin
#undef StartupAxes_Cancel
#undef StartupAxes_Safety
#undef StartupAxes_Service
#undef StartupAxes_SetExtensionHoldTarget

volatile uint32_t g_startup_axes_state=0U,g_startup_axes_cause=0U,g_startup_axes_vm_request=0U;
volatile uint32_t g_startup_group_release_ms=0U;
static uint32_t sg_begin,sg_last;
#if !APP_MOTOR_OFFLINE_ONLY
static uint32_t sg_dm_started;
#endif
volatile uint32_t g_startup_group_fault[12]={0};
/* Existing cause2 branches only. No new threshold or failure decision. */
volatile uint32_t g_startup_group_guard_first[12];
static void StartupGroup_GuardSnapshot(uint32_t branch,uint32_t a,uint32_t b,uint32_t stamp)
{
 taskENTER_CRITICAL();
 if(!g_startup_group_guard_first[0]){
  g_startup_group_guard_first[1]=stamp;g_startup_group_guard_first[2]=branch;
  g_startup_group_guard_first[3]=a;g_startup_group_guard_first[4]=b;
  g_startup_group_guard_first[5]=g_startup_axes_state;
  g_startup_group_guard_first[6]=sg_last;
  g_startup_group_guard_first[7]=stamp-sg_last;
  g_startup_group_guard_first[8]=g_startup_group_go;
  g_startup_group_guard_first[9]=g_startup_axes_vm_request;
  g_startup_group_guard_first[10]=g_dm_jog_state;
  g_startup_group_guard_first[11]=g_group_extension_state;
  g_startup_group_guard_first[0]=1U;
 }
 taskEXIT_CRITICAL();
}
volatile uint32_t g_startup_first_detail[12];
static void StartupGroup_FailAt(uint32_t cause,uint32_t line)
{
    taskENTER_CRITICAL();
    if(!g_startup_first_detail[0]){
        g_startup_first_detail[1]=line;
        g_startup_first_detail[2]=(uint32_t)xTaskGetTickCount();
        g_startup_first_detail[3]=g_startup_axes_state;
        g_startup_first_detail[4]=g_group_extension_state;
        g_startup_first_detail[5]=g_group_extension_cause;
        g_startup_first_detail[6]=g_lift_ruler_cause;
        g_startup_first_detail[7]=g_lift_ruler_rejected;
        g_startup_first_detail[8]=g_lift_ruler_controller.state;
        g_startup_first_detail[9]=g_eh_first_reason;
        g_startup_first_detail[10]=g_extension_home_result;
        g_startup_first_detail[11]=g_dm_jog_first_fault;
        g_startup_first_detail[0]=cause;
    }
    taskEXIT_CRITICAL();
    if(g_startup_axes_state!=5U && g_startup_axes_state!=6U){
        if(!g_startup_group_fault[0]){
            g_startup_group_fault[1]=(uint32_t)xTaskGetTickCount();g_startup_group_fault[2]=g_dm_jog_state;
            g_startup_group_fault[3]=g_dm_jog_result;g_startup_group_fault[4]=g_dm_jog_first_fault;
            g_startup_group_fault[5]=g_dm_jog_stop_result;g_startup_group_fault[6]=g_dm_jog_request;
            g_startup_group_fault[7]=g_dm_can2_motor_state;g_startup_group_fault[8]=DM_CAN2_SourceTransitionPending();
            g_startup_group_fault[9]=g_dm_source_smooth;g_startup_group_fault[10]=g_dm_source_go;
            g_startup_group_fault[11]=g_startup_axes_state;g_startup_group_fault[0]=cause;
        }
        g_startup_axes_state=5U;g_startup_axes_cause=cause;
    }
    GroupExtension_Cancel();g_dm_jog_request=3U;
    if(g_lift_ruler_controller.startup_barrier && g_lift_ruler_controller.state<LRC_DONE)g_lift_ruler_request=LRC_REQUEST_STOP;
#if APP_FAULT_CUT_VM_ENABLE
    g_startup_axes_vm_request=0U;
#endif
}
#define StartupGroup_Fail(cause) StartupGroup_FailAt((cause),__LINE__)
uint32_t StartupAxes_Holding(void)
{return g_startup_axes_state==4U && g_startup_axes_vm_request==1U;}
uint32_t StartupAxes_NormalStopHold(void)
{
    ChassisAutoStatus s;
    if(!StartupAxes_Holding())return 0U;
    (void)ChassisAuto_ReadStatus(&s);
    return !s.active && s.state==CHASSIS_AUTO_DONE && s.result==1U && !s.cause && s.rotation_stop_mask==15U;
}
uint32_t StartupAxes_Begin(void)
{
#if APP_MOTOR_OFFLINE_ONLY
    return 0U;
#else
    if(g_startup_axes_state!=0U)return 0U;
    if(g_extension_calibration_only){
        if(!GroupExtension_Begin())return 0U;
        g_startup_group_go=1U; /* Release extension only; no DM request or PWM command. */
        g_startup_axes_state=1U;g_startup_axes_cause=0U;g_startup_axes_vm_request=1U;return 1U;
    }
    if(!StartupPose_GroupValid() || !(STARTUP_DM_SPEED_SCALE>0.0f && STARTUP_DM_SPEED_SCALE<=1.0f)){
        StartupGroup_Fail(1U);return 0U;
    }
    g_startup_group_go=g_startup_group_pwm_result=g_startup_group_release_ms=0U;
    g_dm_startup_go=0U;sg_dm_started=0U;sg_begin=sg_last=(uint32_t)xTaskGetTickCount();
    if(!GroupExtension_Begin()){StartupGroup_Fail(11U);return 0U;}
    g_startup_axes_cause=0U;g_startup_axes_state=1U;g_startup_axes_vm_request=1U;
    if(!LiftRuler_StartupPrepare()){StartupGroup_Fail(11U);return 0U;}return 1U;
#endif
}
void StartupAxes_Cancel(void)
{
    if(g_extension_calibration_only){GroupExtension_Cancel();g_startup_axes_state=g_group_extension_state;g_startup_axes_cause=g_group_extension_cause;return;}
    if(g_startup_axes_state!=5U){g_startup_axes_state=6U;g_startup_axes_cause=2U;}
    GroupExtension_Cancel();g_dm_jog_request=3U;
    if(g_lift_ruler_controller.startup_barrier && g_lift_ruler_controller.state<LRC_DONE)g_lift_ruler_request=LRC_REQUEST_STOP;
#if APP_FAULT_CUT_VM_ENABLE
    g_startup_axes_vm_request=0U;
#endif
}
#if !APP_MOTOR_OFFLINE_ONLY
extern volatile uint32_t g_it_dm_stop_requested;
static uint32_t StartupGroup_DmStopped(uint32_t line)
{
    if(!g_dm_jog_first_fault){
        if(g_dm_jog_state!=8U || DM_CAN2_SourceTransitionPending())return 0U;
        /* Preserve the originating action fault and cancel the group. */
        if(g_startup_axes_state==4U && g_it_state==9U && g_it_cause &&
           g_it_dm_stop_requested && g_dm_jog_result==2U &&
           g_dm_jog_stop_result==1U && g_dm_can2_motor_state==0U){
            g_it_dm_stop_requested=0U;
            StartupAxes_Cancel();
            return 1U;
        }
    }
    StartupGroup_FailAt(7U,line);
    return 1U;
}
#endif
void StartupAxes_Safety(uint32_t healthy)
{
    uint32_t now=(uint32_t)xTaskGetTickCount();
    if(g_extension_calibration_only){GroupExtension_Safety(healthy);g_startup_axes_state=g_group_extension_state;g_startup_axes_cause=g_group_extension_cause;return;}
    if(g_startup_axes_state>=1U && g_startup_axes_state<=4U){
        GroupExtension_Safety(healthy);
        if(!healthy || (uint32_t)(now-sg_last)>150U){
            StartupGroup_GuardSnapshot(!healthy?1U:2U,healthy,(uint32_t)(now-sg_last),now);
            StartupGroup_Fail(2U);
        }
        else if(g_group_extension_state>=5U)StartupGroup_Fail(11U);
        else if(g_dm_jog_first_fault)StartupGroup_Fail(7U);
        /* v1.12.3: no startup total duration limit. */
    }
}
void StartupAxes_Service(uint32_t platform_ready,uint32_t can_guard_ready)
{
#if !APP_MOTOR_OFFLINE_ONLY
    uint32_t now=(uint32_t)xTaskGetTickCount();PowerCommandStatus power;
    if(g_extension_calibration_only){GroupExtension_Service(platform_ready,can_guard_ready);g_startup_axes_state=g_group_extension_state;g_startup_axes_cause=g_group_extension_cause;return;}
    if(g_startup_axes_state==5U || g_startup_axes_state==6U){
        GroupExtension_Service(0U,0U);
        if(g_dm_jog_request || DM_CAN2_JogIsBusy() || g_dm_posvel_holding)DM_CAN2_ModuleService(0U,0U);
        return;
    }
    if(g_startup_axes_state<1U || g_startup_axes_state>4U)return;
    sg_last=now;
    LiftRuler_DebugService();
    if(g_lift_ruler_cause || g_lift_ruler_rejected){StartupGroup_Fail(11U);return;}
    if(!platform_ready){StartupGroup_GuardSnapshot(3U,platform_ready,can_guard_ready,now);StartupGroup_Fail(2U);return;}
    Power_ReadCommandStatus(&power);
    if(!power.active || !can_guard_ready){
        if(g_startup_group_go){StartupGroup_GuardSnapshot(4U,power.active,can_guard_ready,now);StartupGroup_Fail(2U);}
        else GroupExtension_Service(platform_ready,can_guard_ready);
        return;
    }
    if(g_startup_axes_state==1U)g_startup_axes_state=2U;
    if(!sg_dm_started){
        g_dm_point_enable=1U;g_dm_posvel_speed_deg_s=DM_CAN2_POSVEL_SPEED_DEG_S*STARTUP_DM_SPEED_SCALE;
        g_dm_jog_request=6U;sg_dm_started=1U;
    }
    DM_CAN2_ModuleService(1U,0U);
    if(StartupGroup_DmStopped(__LINE__))return;
    GroupExtension_Service(platform_ready,can_guard_ready);
    if(g_group_extension_state>=5U){StartupGroup_Fail(11U);return;}
    DM_CAN2_ModuleService(1U,0U);
    if(StartupGroup_DmStopped(__LINE__))return;
    if(!g_startup_group_go && g_group_extension_state==2U && eh_phase>=5U &&
       g_dm_jog_state==3U && g_dm_can2_motor_state==1U &&
       g_lift_ruler_controller.phase==23U && !g_lift_ruler_controller.home_started){
        /* PWM、CAN1回零、CAN2放行在同一服务轮串行提交，非硬件同步。 */
        /* 临界区只含PWM寄存器操作和标志发布，不在临界区内等CAN。 */
        taskENTER_CRITICAL();
        if(g_startup_axes_state==2U && g_startup_axes_vm_request && g_group_extension_state==2U){
            g_startup_group_pwm_result=StartupPose_GroupCommand();
            if(g_startup_group_pwm_result==1U && g_startup_axes_state==2U && g_startup_axes_vm_request){
                g_startup_group_release_ms=now;g_startup_group_go=g_dm_startup_go=1U;
                g_lift_ruler_controller.startup_release=1U;
            }
        }
        taskEXIT_CRITICAL();
        if(g_startup_axes_state!=2U || !g_startup_axes_vm_request)return;
        if(g_startup_group_pwm_result!=1U){StartupGroup_Fail(12U);return;}
        LiftRuler_DebugService();
        GroupExtension_Service(platform_ready,can_guard_ready);
        if(g_startup_axes_state>=5U || !g_startup_axes_vm_request){GroupExtension_Cancel();return;}
        if(g_group_extension_state>=5U){StartupGroup_Fail(11U);return;}
        taskENTER_CRITICAL();
        if(g_startup_axes_state==2U && g_startup_axes_vm_request && g_group_extension_state==3U)
            g_startup_axes_state=3U;
        taskEXIT_CRITICAL();
        if(g_startup_axes_state!=3U || !g_startup_axes_vm_request){GroupExtension_Cancel();return;}
        if(g_group_extension_state>=5U){StartupGroup_Fail(11U);return;}
        DM_CAN2_ModuleService(1U,0U);
    }
    taskENTER_CRITICAL();
    if(g_startup_axes_state==3U && g_startup_axes_vm_request && g_group_extension_state==4U && g_extension_home_reported &&
       g_lift_ruler_state==LRC_DONE && g_lift_ruler_controller.top_valid &&
       g_dm_jog_state==7U && g_dm_jog_result==1U && g_dm_posvel_holding &&
       (uint32_t)(now-g_startup_group_release_ms)>=STARTUP_GROUP_SERVO_SETTLE_MS){
        g_vehicle_lift_reference_valid=g_vehicle_lift_feedback_valid=1U;
        g_vehicle_lift_current_deg=(float)g_lift_ruler_controller.position_after_raw/
          (float)g_lift_ruler_controller.top_scale;
        g_startup_axes_state=4U;g_dm_posvel_speed_deg_s=DM_CAN2_POSVEL_SPEED_DEG_S;
    }
    taskEXIT_CRITICAL();
#else
    (void)platform_ready;(void)can_guard_ready;
#endif
}
void StartupAxes_SetExtensionHoldTarget(float target)
{
    /* Forward to the extension controller instead of dropping the request. */
    GroupExtension_SetHoldTarget(target);
}
