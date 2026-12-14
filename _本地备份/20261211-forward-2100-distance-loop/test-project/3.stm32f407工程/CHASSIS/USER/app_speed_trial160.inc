#include <stdio.h>
#include <math.h>
#include "app_entry.h"
#include "chassis_odometry.h"
#include "heading_controller.h"
#include "heading_source.h"
#include "icm45686_raw.h"

enum {
    TRIAL_IDLE, TRIAL_PRIMING, TRIAL_SETUP, TRIAL_ACTIVE, TRIAL_STOPPING, TRIAL_FINISHED
};
enum {
    TRIAL_OK, TRIAL_CANCELLED, TRIAL_PREFLIGHT, TRIAL_OPTIONS, TRIAL_HEADING,
    TRIAL_COMMAND, TRIAL_CAN, TRIAL_DISTANCE_FEEDBACK, TRIAL_DISTANCE_TIMEOUT
};
enum { TRIAL_RUN_ID=1U, TRIAL_PREPARE_MS=5000U, TRIAL_HWT_AGE_MS=100U };

#define TRIAL_DISTANCE_LOOP (APP_SPEED_TRIAL160_DIRECTION==0U && !VEHICLE_SPEED_TRIAL160_VM_SETUP_ONLY)
#if TRIAL_DISTANCE_LOOP
enum {
    TRIAL_DISTANCE_MM=2100U, TRIAL_STOP_MM=2096U, TRIAL_RISE_LAST=11U,
    TRIAL_ODOM_MAX_AGE_MS=150U, TRIAL_ACTIVE_TIMEOUT_MS=6000U
};
typedef struct {
    uint32_t batch_ms;
    int32_t progress_dmm;
    uint16_t age_ms, cap_rpm;
} SpeedTrialDistance;
static ChassisOdometry s_trial_odom;
static SpeedTrialDistance s_trial_distances[80];
static uint32_t s_trial_distance_count, s_trial_distance_zero;
#endif

#if !VEHICLE_SPEED_TRIAL160_VM_SETUP_ONLY
/* 80 ms wheel-speed averages use per-wheel 0/20/40/60 ms offsets. */
static const uint16_t s_trial_rpm[][4] = {
    {3,5,9,14},
    {19,26,34,43},
    {52,63,75,87},
    {99,112,124,136},
    {149,161,174,186},
    {198,211,223,236},
    {248,260,273,285},
    {298,310,322,334},
    {344,354,363,371},
    {377,383,388,391},
    {394,395,396,397},
    {397,397,397,397},
    {397,397,397,397},
    {397,397,397,397},
    {397,397,397,396},
    {396,395,394,392},
    {390,386,382,378},
    {372,366,359,352},
    {344,335,325,315},
    {305,294,283,272},
    {261,250,239,228},
    {217,206,195,184},
    {173,161,150,139},
    {128,117,106,95},
    {85,74,65,56},
    {47,40,33,26},
    {21,16,11,8},
    {5,3,1,1},
    {0,0,0,0},
    {0,0,0,0},
};
#endif

typedef struct {
    uint32_t generation, slot_ms, tx_ms, ack_ms;
    uint8_t address, flags;
    int16_t target_rpm;
} SpeedTrialCommand;
typedef struct {
    uint32_t reply_ms, position_counts;
    int32_t speed_decirpm;
    uint8_t address, sign;
} SpeedTrialWheel;
typedef struct {
    uint32_t angle_ms, rate_ms;
    int32_t yaw_cdeg, wz_cdps;
    uint32_t valid_mask;
} SpeedTrialHeading;
typedef struct {
    uint32_t sample_ms, sequence;
    int16_t accel[3], gyro[3], temperature;
} SpeedTrialIcm;

#if TRIAL_DISTANCE_LOOP
static SpeedTrialCommand s_trial_commands[352];
static SpeedTrialWheel s_trial_wheels[384];
#else
static SpeedTrialCommand s_trial_commands[192];
static SpeedTrialWheel s_trial_wheels[160];
#endif
static SpeedTrialHeading s_trial_headings[512];
static SpeedTrialIcm s_trial_icm[512];
static ChassisMotorCommand s_trial_pending_commands[4];
static uint32_t s_trial_command_count, s_trial_wheel_count, s_trial_heading_count, s_trial_icm_count;
static uint32_t s_trial_command_mask, s_trial_command_slot, s_trial_overflow;
static uint32_t s_trial_wheel_ms[4], s_trial_hwt_sequence, s_trial_icm_sequence;
static uint32_t s_trial_phase, s_trial_reason, s_trial_tick, s_trial_record;
#if !VEHICLE_SPEED_TRIAL160_VM_SETUP_ONLY
static uint32_t s_trial_index;
static float s_trial_target_yaw;
static HeadingHoldController s_trial_heading;
#endif
static volatile uint32_t s_trial_start_request, s_trial_cancel_request;
static volatile uint32_t s_trial_export_ready;
static ChassisZone2CanStatus s_trial_terminal;
static uint32_t s_trial_hold_log_ms, s_trial_hold_final_logged;

void AppChassis_SpeedTrialKey(void)
{
    if (s_trial_start_request) s_trial_cancel_request=1U;
    else s_trial_start_request=1U;
}

#if !VEHICLE_SPEED_TRIAL160_VM_SETUP_ONLY
static uint32_t SpeedTrial_Heading(uint32_t now,AppHeadingSource *heading)
{
    return App_HeadingSourceRead(heading) && heading->healthy &&
        App_HeadingFrameAge(heading,now,1U)<=TRIAL_HWT_AGE_MS &&
        App_HeadingFrameAge(heading,now,2U)<=TRIAL_HWT_AGE_MS;
}
#endif

static void SpeedTrial_Stop(uint32_t reason)
{
    if (s_trial_phase==TRIAL_STOPPING) return;
    s_trial_reason=reason;
    (void)ChassisAuto_Zone2Disarm();
    s_trial_phase=TRIAL_STOPPING;
}

static void SpeedTrial_CheckBeforeCan(void)
{
#if VEHICLE_SPEED_TRIAL160_VM_SETUP_ONLY
    if (s_trial_cancel_request &&
        (s_trial_phase==TRIAL_PRIMING || s_trial_phase==TRIAL_SETUP))
        SpeedTrial_Stop(TRIAL_CANCELLED);
#else
    AppHeadingSource heading;
    uint32_t now=(uint32_t)xTaskGetTickCount()*portTICK_PERIOD_MS;
    if (s_trial_phase!=TRIAL_PRIMING && s_trial_phase!=TRIAL_ACTIVE) return;
    if (s_trial_cancel_request) SpeedTrial_Stop(TRIAL_CANCELLED);
    else if (s_trial_record && !SpeedTrial_Heading(now,&heading)) SpeedTrial_Stop(TRIAL_HEADING);
#endif
}

static void SpeedTrial_Trace(const ChassisZone2CanStatus *status)
{
    const uint32_t command_capacity=sizeof(s_trial_commands)/sizeof(s_trial_commands[0]);
    const uint32_t wheel_capacity=sizeof(s_trial_wheels)/sizeof(s_trial_wheels[0]);
    const uint32_t heading_capacity=sizeof(s_trial_headings)/sizeof(s_trial_headings[0]);
#if ICM45686_RAW_ENABLE
    const uint32_t icm_capacity=sizeof(s_trial_icm)/sizeof(s_trial_icm[0]);
#endif
    AppHeadingSource heading;
#if ICM45686_RAW_ENABLE
    IcmRawStatus icm;
#endif
    uint32_t i;
#if ICM45686_RAW_ENABLE
    uint32_t publication;
#endif
    for (i=0U;i<4U;i++) {
        uint32_t bit=1UL<<i;
        if ((status->attempt_mask&bit) && !(s_trial_command_mask&bit)) {
            s_trial_command_mask|=bit;
            if (s_trial_command_count<command_capacity) {
                const ChassisMotorCommand *command=&s_trial_pending_commands[i];
                SpeedTrialCommand *event=&s_trial_commands[s_trial_command_count++];
                event->generation=status->attempt_generation;
                event->slot_ms=s_trial_command_slot+i*20U;
                event->tx_ms=status->tx_ms[i];
                event->ack_ms=status->reply_ms[i];
                event->address=command->address;
                event->target_rpm=command->direction ? -(int16_t)command->speed_raw : (int16_t)command->speed_raw;
                event->flags=((status->possible_mask&bit)?1U:0U) |
                    ((status->tx_complete_mask&bit)?2U:0U) | ((status->ack_mask&bit)?4U:0U);
            } else s_trial_overflow|=1U;
        }
        if ((status->position_mask&bit) && s_trial_wheel_ms[i]!=status->wheel_ms[i]) {
            s_trial_wheel_ms[i]=status->wheel_ms[i];
            if (s_trial_wheel_count<wheel_capacity) {
                SpeedTrialWheel *event=&s_trial_wheels[s_trial_wheel_count++];
                event->reply_ms=status->wheel_ms[i];
                event->position_counts=status->position_counts[i];
                event->speed_decirpm=status->wheel_decirpm[i];
                event->address=(uint8_t)(i+1U);
                event->sign=(uint8_t)status->position_sign[i];
            } else s_trial_overflow|=2U;
        }
    }
    if (App_HeadingSourceRead(&heading) && heading.sequence!=s_trial_hwt_sequence) {
        s_trial_hwt_sequence=heading.sequence;
        if (s_trial_heading_count<heading_capacity) {
            SpeedTrialHeading *event=&s_trial_headings[s_trial_heading_count++];
            event->angle_ms=heading.angle_ms;
            event->rate_ms=heading.rate_ms;
            event->valid_mask=heading.valid_mask;
            event->yaw_cdeg=(int32_t)(heading.yaw_deg*100.0f);
            event->wz_cdps=(int32_t)(heading.rate_dps*100.0f);
        } else s_trial_overflow|=4U;
    }
#if ICM45686_RAW_ENABLE
    if (AppIcm_ReadPublished(&icm,&publication) && icm.state==ICM_RAW_READY &&
        icm.fresh && icm.sample_sequence!=s_trial_icm_sequence) {
        s_trial_icm_sequence=icm.sample_sequence;
        if (s_trial_icm_count<icm_capacity) {
            SpeedTrialIcm *event=&s_trial_icm[s_trial_icm_count++];
            event->sample_ms=icm.sample_tick_ms;
            event->sequence=icm.sample_sequence;
            event->temperature=icm.raw_temperature;
            for (i=0U;i<3U;i++) {
                event->accel[i]=icm.raw_accel[i];
                event->gyro[i]=icm.raw_gyro[i];
            }
        } else s_trial_overflow|=8U;
    }
#endif
}

#if !VEHICLE_SPEED_TRIAL160_VM_SETUP_ONLY
#if TRIAL_DISTANCE_LOOP
static void SpeedTrial_UpdateDistance(const ChassisZone2CanStatus *status,
                                      const AppHeadingSource *heading,uint32_t now)
{
    if (!s_trial_odom.configured) {
        if (!status->zero_confirmed) return;
        s_trial_target_yaw=heading->yaw_deg;
        (void)ChassisOdometry_SetPose(&s_trial_odom,0.0f,0.0f,0.0f,s_trial_target_yaw);
    }
    for (uint32_t i=0U;i<4U;i++) {
        if (status->position_mask&(1UL<<i))
            ChassisOdometry_Wheel(&s_trial_odom,i,status->position_sign[i],
                                  status->position_counts[i],status->wheel_ms[i]);
    }
    ChassisOdometry_Yaw(&s_trial_odom,heading->yaw_deg,heading->angle_ms);
    ChassisOdometry_Update(&s_trial_odom,now);
}
#endif

static void SpeedTrial_Drive(const ChassisZone2CanStatus *status,uint32_t now)
{
    ChassisMotorCommand commands[4];
    AppHeadingSource heading;
    uint32_t i, profile;
    uint16_t base[4]={0U,0U,0U,0U};
    int32_t trim=0;
#if TRIAL_DISTANCE_LOOP
    uint32_t cap_rpm=0U, at_end=0U;
    if (now-s_trial_tick>=TRIAL_ACTIVE_TIMEOUT_MS) {
        SpeedTrial_Stop(TRIAL_DISTANCE_TIMEOUT);
        return;
    }
#else
    const uint32_t batch_count=sizeof(s_trial_rpm)/sizeof(s_trial_rpm[0]);
#endif
    if (!status->ready) return;
#if TRIAL_DISTANCE_LOOP
    if (s_trial_distance_zero && status->zero_confirmed) {
#else
    if (s_trial_index==batch_count && status->zero_confirmed) {
#endif
        SpeedTrial_Stop(TRIAL_OK);
        return;
    }
    if (!SpeedTrial_Heading(now,&heading)) {
        SpeedTrial_Stop(TRIAL_HEADING);
        return;
    }
    s_trial_record=1U;
#if TRIAL_DISTANCE_LOOP
    SpeedTrial_UpdateDistance(status,&heading,now);
    profile=s_trial_odom.status.valid &&
            s_trial_odom.status.age_ms<=TRIAL_ODOM_MAX_AGE_MS;
    if (s_trial_index && !profile && !s_trial_distance_zero) {
        SpeedTrial_Stop(TRIAL_DISTANCE_FEEDBACK);
        return;
    }
    if (profile) {
        const float braking_mm_s2=1200.0f;
        const float delay_speed=braking_mm_s2*0.48f;
        const float mm_s_per_rpm=g_chassis_geometry.wheel_diameter_mm*
            (3.14159265f/60.0f)*CHASSIS_FORWARD_DISTANCE_SCALE;
        const float remaining=(float)TRIAL_STOP_MM-s_trial_odom.status.x_mm;
        at_end=remaining<=0.0f;
        profile=!at_end && !s_trial_distance_zero;
        if (profile) {
            const float limit_mm_s=sqrtf(delay_speed*delay_speed+
                2.0f*braking_mm_s2*remaining)-delay_speed;
            cap_rpm=(uint32_t)(limit_mm_s/mm_s_per_rpm);
            if (cap_rpm<4U) cap_rpm=4U;
            if (cap_rpm>APP_SPEED_TRIAL160_BASE_RPM) cap_rpm=APP_SPEED_TRIAL160_BASE_RPM;
        }
    }
#else
    profile=s_trial_index<batch_count && (s_trial_index || status->zero_confirmed);
#endif
    if (profile) {
        uint32_t limit=APP_SPEED_TRIAL160_HEADING_MAX_RPM;
        float kp=APP_SPEED_TRIAL160_HEADING_KP_RPM_PER_DEG;
        float kd=APP_SPEED_TRIAL160_HEADING_KD_RPM_PER_DPS;
        float correction;
        if (APP_SPEED_TRIAL160_DIRECTION==0U) {
            kp=APP_SPEED_TRIAL160_FORWARD_HEADING_KP_RPM_PER_DEG;
            kd=APP_SPEED_TRIAL160_FORWARD_HEADING_KD_RPM_PER_DPS;
        } else if (APP_SPEED_TRIAL160_DIRECTION==2U) {
            kp=APP_SPEED_TRIAL160_LEFT_HEADING_KP_RPM_PER_DEG;
            kd=APP_SPEED_TRIAL160_LEFT_HEADING_KD_RPM_PER_DPS;
        } else if (APP_SPEED_TRIAL160_DIRECTION==3U) {
            kp=APP_SPEED_TRIAL160_RIGHT_HEADING_KP_RPM_PER_DEG;
            kd=APP_SPEED_TRIAL160_RIGHT_HEADING_KD_RPM_PER_DPS;
        }
        float error;
        if (s_trial_index==0U) {
#if !TRIAL_DISTANCE_LOOP
            s_trial_target_yaw=heading.yaw_deg;
#endif
            s_trial_heading=(HeadingHoldController){0};
        }
        for (i=0U;i<4U;i++) {
            base[i]=s_trial_rpm[s_trial_index][i];
#if TRIAL_DISTANCE_LOOP
            if (base[i]>cap_rpm) base[i]=(uint16_t)cap_rpm;
#endif
            if (base[i]<limit) limit=base[i];
        }
        correction=0.0f;
        (void)HeadingController_HoldStepRoute(&s_trial_heading,s_trial_target_yaw,
            heading.yaw_deg,heading.rate_dps,now,kp,kd,
            (float)APP_SPEED_TRIAL160_HEADING_MAX_RPM,&correction,&error);
#if APP_SPEED_TRIAL160_DIRECTION == 2U && VEHICLE_SPEED_TRIAL160_LEFT_SOFT_ACCEL && VEHICLE_SPEED_TRIAL160_LEFT_YAW_FEEDFORWARD && !VEHICLE_SPEED_TRIAL_LATERAL_PEAK120
        /* Batches 7-11 counter the repeatable left yaw before it builds. */
        if (s_trial_index>=6U && s_trial_index<=10U) {
            correction-=(s_trial_index==6U || s_trial_index==10U) ? 1.5f : 3.0f;
        }
#elif APP_SPEED_TRIAL160_DIRECTION == 2U && VEHICLE_SPEED_TRIAL160_LEFT_SOFT_ACCEL && VEHICLE_SPEED_TRIAL160_LEFT_EARLY_DAMPING && !VEHICLE_SPEED_TRIAL_LATERAL_PEAK120
        /* Batches 6-13 cover the early rising-speed window, with half weight at each edge. */
        if (s_trial_index>=5U && s_trial_index<=12U) {
            float extra=-0.10f*heading.rate_dps;
            if (extra>4.0f) extra=4.0f;
            if (extra<-4.0f) extra=-4.0f;
            if (s_trial_index==5U || s_trial_index==12U) extra*=0.5f;
            correction+=extra;
        }
#endif
        if (correction>(float)limit) correction=(float)limit;
        if (correction<-(float)limit) correction=-(float)limit;
        trim=(int32_t)(correction+(correction<0.0f ? -0.5f : 0.5f));
    }
    for (i=0U;i<4U;i++) {
        /* LR, RR, LF, RF. Left uses + - - + in logical wheel coordinates. */
        uint32_t reverse=(APP_SPEED_TRIAL160_DIRECTION&1U) ^
            (APP_SPEED_TRIAL160_DIRECTION>=2U && (i==1U || i==2U));
        int32_t rpm=base[i];
        /* Positive yaw slows the left wheels and speeds up the right wheels. */
        rpm+=((i&1U)^reverse) ? trim : -trim;
        commands[i].address=(uint8_t)(i+1U);
        commands[i].direction=(uint8_t)(g_chassis_forward_direction[i]^reverse);
        commands[i].speed_raw=(uint16_t)rpm;
    }
#if APP_SPEED_TRIAL160_DIRECTION == 0U
    if (profile) {
        const float mean_rpm=.25f*(float)(base[0]+base[1]+base[2]+base[3]);
        const float heading_error=HeadingController_ErrorDeg(s_trial_target_yaw,heading.yaw_deg);
        const float offset=mean_rpm*sinf(heading_error*0.01745329252f);
        int32_t lateral_rpm=(int32_t)(offset+(offset<0.0f ? -.5f : .5f));
        const int32_t cap=(int32_t)APP_SPEED_TRIAL160_MAX_RPM;
        int32_t low=-cap,high=cap;
        for (i=0U;i<4U;i++) {
            const int32_t rpm=(int32_t)commands[i].speed_raw;
            const uint32_t opposing=i==1U || i==2U;
            const int32_t minimum=opposing ? rpm-cap : -rpm;
            const int32_t maximum=opposing ? rpm : cap-rpm;
            if (minimum>low) low=minimum;
            if (maximum<high) high=maximum;
        }
        if (lateral_rpm<low) lateral_rpm=low;
        if (lateral_rpm>high) lateral_rpm=high;
        for (i=0U;i<4U;i++) {
            const int32_t rpm=(int32_t)commands[i].speed_raw;
            commands[i].speed_raw=(uint16_t)(rpm+((i==1U || i==2U) ? -lateral_rpm : lateral_rpm));
        }
    }
#endif
    if (ChassisAuto_Zone2SubmitAt(TRIAL_RUN_ID,status->session,status->ack_generation+1U,
                                status->next_batch_ms,commands)) {
        for (i=0U;i<4U;i++) s_trial_pending_commands[i]=commands[i];
        s_trial_command_slot=status->next_batch_ms;
        s_trial_command_mask=0U;
#if TRIAL_DISTANCE_LOOP
        if (profile || at_end) {
            if (s_trial_distance_count<sizeof(s_trial_distances)/sizeof(s_trial_distances[0])) {
                SpeedTrialDistance *event=&s_trial_distances[s_trial_distance_count++];
                event->batch_ms=status->next_batch_ms;
                event->progress_dmm=(int32_t)(s_trial_odom.status.x_mm*10.0f);
                event->age_ms=(uint16_t)s_trial_odom.status.age_ms;
                event->cap_rpm=(uint16_t)cap_rpm;
            } else s_trial_overflow|=16U;
        }
        if (at_end) s_trial_distance_zero=1U;
        if (profile && s_trial_index<TRIAL_RISE_LAST) s_trial_index++;
#else
        if (profile) s_trial_index++;
#endif
    } else SpeedTrial_Stop(TRIAL_COMMAND);
}
#endif

static void SpeedTrial_Step(void)
{
    ChassisZone2CanStatus status;
#if !VEHICLE_SPEED_TRIAL160_VM_SETUP_ONLY
    AppHeadingSource heading;
#endif
    uint32_t now=(uint32_t)xTaskGetTickCount()*portTICK_PERIOD_MS;
    if (!s_trial_start_request) return;
    /* A second PC13 press releases a completed successful hold. */
    if (s_trial_phase==TRIAL_FINISHED) {
        if (s_trial_reason==TRIAL_OK && g_vm_test_request && !g_chassis_auto_cut_vm) {
            ChassisAuto_Zone2Read(&status);
            if (status.feedback_ready && status.position_mask==0x0FU &&
                status.status_mask==0x0FU) {
                taskENTER_CRITICAL();
                s_trial_terminal=status;
                taskEXIT_CRITICAL();
            }
        }
        if (s_trial_cancel_request) {
            s_trial_cancel_request=0U;
            (void)ChassisAuto_Zone2Disarm();
        }
        return;
    }
    if (s_trial_phase==TRIAL_IDLE) {
        s_trial_tick=now;
        s_trial_phase=TRIAL_PRIMING;
    }
    ChassisAuto_Zone2Read(&status);
    if (s_trial_record) SpeedTrial_Trace(&status);
#if VEHICLE_SPEED_TRIAL160_VM_SETUP_ONLY
    if (s_trial_phase==TRIAL_PRIMING) {
        if (s_trial_cancel_request) SpeedTrial_Stop(TRIAL_CANCELLED);
        else if (now-s_trial_tick>=TRIAL_PREPARE_MS ||
                 g_can_test_result>1U || g_safety_fault || g_rtos_fault ||
                 g_chassis_auto_cut_vm)
            SpeedTrial_Stop(TRIAL_PREFLIGHT);
        else if (ChassisAuto_Zone2Prime(TRIAL_RUN_ID) &&
            status.feedback_ready && g_can_guard_ready)
            s_trial_phase=TRIAL_SETUP;
    } else if (s_trial_phase==TRIAL_SETUP) {
        if (s_trial_cancel_request) SpeedTrial_Stop(TRIAL_CANCELLED);
        else if (status.cause || !status.feedback_ready || !g_can_guard_ready ||
                 !g_vm_test_request || g_can_test_result>1U || g_safety_fault || g_rtos_fault ||
                 g_chassis_auto_cut_vm)
            SpeedTrial_Stop(status.cause ? TRIAL_CAN : TRIAL_PREFLIGHT);
        else if (!ChassisAuto_Zone2Prime(TRIAL_RUN_ID)) SpeedTrial_Stop(TRIAL_PREFLIGHT);
    }
#else
    if (s_trial_phase==TRIAL_PRIMING) {
        if (s_trial_cancel_request) SpeedTrial_Stop(TRIAL_CANCELLED);
        else if (status.options_result) SpeedTrial_Stop(TRIAL_OPTIONS);
        else if (now-s_trial_tick>=TRIAL_PREPARE_MS || g_can_test_result>1U ||
                 g_safety_fault || g_rtos_fault || g_chassis_auto_cut_vm)
            SpeedTrial_Stop(TRIAL_PREFLIGHT);
        else if (SpeedTrial_Heading(now,&heading) && ChassisAuto_Zone2Prime(TRIAL_RUN_ID) &&
            status.options_mask==0x0FU && status.feedback_ready && g_can_guard_ready &&
            ChassisAuto_Zone2Begin(TRIAL_RUN_ID,g_chassis_auto_session)) {
#if TRIAL_DISTANCE_LOOP
            s_trial_tick=now;
#endif
            s_trial_phase=TRIAL_ACTIVE;
        }
    } else if (s_trial_phase==TRIAL_ACTIVE) {
        if (status.cause || !g_chassis_auto_active || !g_vm_test_request || g_chassis_auto_cut_vm)
            SpeedTrial_Stop(TRIAL_CAN);
        else SpeedTrial_Drive(&status,now);
    }
#endif
    if (s_trial_phase==TRIAL_STOPPING && !g_chassis_auto_active) {
        if (s_trial_reason==TRIAL_OK && (!status.wheel_quiet || status.cause)) s_trial_reason=TRIAL_CAN;
        /* Keep VM active after a quiet success until PC13 releases it. */
        if (s_trial_reason!=TRIAL_OK) (void)ChassisAuto_Zone2Disarm();
        taskENTER_CRITICAL();
        s_trial_terminal=status;
        taskEXIT_CRITICAL();
        s_trial_phase=TRIAL_FINISHED;
        s_trial_hold_log_ms=now-200U;
        s_trial_hold_final_logged=0U;
        __DMB();
        s_trial_export_ready=1U;
    }
}

/* Export from the lower-priority app task after STOP, so formatting and the
 * wireless backpressure cannot consume a CAN slot or block vehicle stopping. */
void AppChassis_SpeedTrialLog(void)
{
    static uint32_t section, cursor;
    char line[192];
    uint32_t count, now;
    ChassisZone2CanStatus hold, terminal;
    if (!s_trial_export_ready || section>7U) return;
    __DMB();
    taskENTER_CRITICAL();
    terminal=s_trial_terminal;
    taskEXIT_CRITICAL();
    now=(uint32_t)xTaskGetTickCount()*portTICK_PERIOD_MS;
    if (s_trial_reason==TRIAL_OK && g_vm_test_request && !g_chassis_auto_cut_vm &&
        section>0U && now-s_trial_hold_log_ms>=200U) {
        ChassisAuto_Zone2Read(&hold);
        if (hold.feedback_ready && hold.position_mask==0x0FU &&
            hold.status_mask==0x0FU) {
            (void)snprintf(line,sizeof(line),"T160_HOLD,0,%lu,%u,%u,%u,%lu,%lu,%u,%ld,%lu,%lu,%u,%ld,%lu,%lu,%u,%ld,%lu,%lu,%u,%ld\r\n",
                (unsigned long)now,(unsigned)hold.position_mask,(unsigned)hold.status_mask,
                (unsigned)hold.wheel_quiet,
                (unsigned long)hold.wheel_ms[0],(unsigned long)hold.position_counts[0],(unsigned)hold.position_sign[0],(long)hold.wheel_decirpm[0],
                (unsigned long)hold.wheel_ms[1],(unsigned long)hold.position_counts[1],(unsigned)hold.position_sign[1],(long)hold.wheel_decirpm[1],
                (unsigned long)hold.wheel_ms[2],(unsigned long)hold.position_counts[2],(unsigned)hold.position_sign[2],(long)hold.wheel_decirpm[2],
                (unsigned long)hold.wheel_ms[3],(unsigned long)hold.position_counts[3],(unsigned)hold.position_sign[3],(long)hold.wheel_decirpm[3]);
            if (App_DebugSendString(line)==1U) {
                s_trial_hold_log_ms=now;
                return;
            }
        }
    }
    if (section==0U) {
        count=1U;
        (void)snprintf(line,sizeof(line),"T160_BEGIN,%u,%lu,%lu,%lu,%lu,%lu,%lu\r\n",
            APP_SPEED_TRIAL160_DIRECTION,(unsigned long)s_trial_reason,
            (unsigned long)terminal.state,(unsigned long)terminal.cause,
            (unsigned long)terminal.wheel_quiet,(unsigned long)terminal.stop_ack_ms,
            (unsigned long)terminal.options_result);
    } else if (section==1U) {
        count=4U;
#if VEHICLE_SPEED_TRIAL160_VM_SETUP_ONLY
        (void)snprintf(line,sizeof(line),"T160_OPT,%lu,%lu,0x%04X,%u\r\n",
            (unsigned long)(cursor+1U),(unsigned long)terminal.options_ms[cursor],
            (unsigned)terminal.options_flags[cursor],
            (unsigned)((terminal.options_flags[cursor]&0x0086U)==0x0006U));
#else
        (void)snprintf(line,sizeof(line),"T160_OPT,%lu,%lu,%u,%lu\r\n",
            (unsigned long)(cursor+1U),(unsigned long)terminal.options_ms[cursor],
            (unsigned)terminal.options_flags[cursor],
            (unsigned long)((terminal.options_mask>>cursor)&1U));
#endif
    } else if (section==2U && cursor<s_trial_command_count) {
        const SpeedTrialCommand *event=&s_trial_commands[cursor];
        count=s_trial_command_count;
        (void)snprintf(line,sizeof(line),"T160_C,%lu,%u,%d,%lu,%lu,%lu,%u\r\n",
            (unsigned long)event->generation,(unsigned)event->address,(int)event->target_rpm,
            (unsigned long)event->slot_ms,(unsigned long)event->tx_ms,(unsigned long)event->ack_ms,
            (unsigned)event->flags);
    } else if (section==3U && cursor<s_trial_wheel_count) {
        const SpeedTrialWheel *event=&s_trial_wheels[cursor];
        count=s_trial_wheel_count;
        (void)snprintf(line,sizeof(line),"T160_W,%u,%lu,%ld,%u,%lu\r\n",
            (unsigned)event->address,(unsigned long)event->reply_ms,(long)event->speed_decirpm,
            (unsigned)event->sign,(unsigned long)event->position_counts);
    } else if (section==4U && cursor<s_trial_heading_count) {
        const SpeedTrialHeading *event=&s_trial_headings[cursor];
        count=s_trial_heading_count;
        (void)snprintf(line,sizeof(line),"T160_H,%lu,%lu,%ld,%ld,%lu\r\n",
            (unsigned long)event->angle_ms,(unsigned long)event->rate_ms,(long)event->yaw_cdeg,
            (long)event->wz_cdps,(unsigned long)event->valid_mask);
    } else if (section==5U && cursor<s_trial_icm_count) {
        const SpeedTrialIcm *event=&s_trial_icm[cursor];
        count=s_trial_icm_count;
        (void)snprintf(line,sizeof(line),"T160_I,%lu,%lu,%d,%d,%d,%d,%d,%d,%d\r\n",
            (unsigned long)event->sample_ms,(unsigned long)event->sequence,
            (int)event->accel[0],(int)event->accel[1],(int)event->accel[2],
            (int)event->gyro[0],(int)event->gyro[1],(int)event->gyro[2],(int)event->temperature);
#if TRIAL_DISTANCE_LOOP
    } else if (section==6U && cursor<s_trial_distance_count) {
        const SpeedTrialDistance *event=&s_trial_distances[cursor];
        count=s_trial_distance_count;
        (void)snprintf(line,sizeof(line),"T160_D,%lu,%ld,%ld,%u,%u\r\n",
            (unsigned long)event->batch_ms,(long)event->progress_dmm,
            (long)((int32_t)(TRIAL_DISTANCE_MM*10U)-event->progress_dmm),
            (unsigned)event->age_ms,(unsigned)event->cap_rpm);
#endif
    } else if (section==7U) {
        if (s_trial_reason==TRIAL_OK && !s_trial_hold_final_logged) {
            hold=terminal;
            (void)snprintf(line,sizeof(line),"T160_HOLD,1,%lu,%u,%u,%u,%lu,%lu,%u,%ld,%lu,%lu,%u,%ld,%lu,%lu,%u,%ld,%lu,%lu,%u,%ld\r\n",
                (unsigned long)now,(unsigned)hold.position_mask,(unsigned)hold.status_mask,
                (unsigned)hold.wheel_quiet,
                (unsigned long)hold.wheel_ms[0],(unsigned long)hold.position_counts[0],(unsigned)hold.position_sign[0],(long)hold.wheel_decirpm[0],
                (unsigned long)hold.wheel_ms[1],(unsigned long)hold.position_counts[1],(unsigned)hold.position_sign[1],(long)hold.wheel_decirpm[1],
                (unsigned long)hold.wheel_ms[2],(unsigned long)hold.position_counts[2],(unsigned)hold.position_sign[2],(long)hold.wheel_decirpm[2],
                (unsigned long)hold.wheel_ms[3],(unsigned long)hold.position_counts[3],(unsigned)hold.position_sign[3],(long)hold.wheel_decirpm[3]);
            if (App_DebugSendString(line)==1U) s_trial_hold_final_logged=1U;
            return;
        }
        count=1U;
        (void)snprintf(line,sizeof(line),"T160_END,%lu,%lu,%lu,%lu,%lu\r\n",
            (unsigned long)s_trial_command_count,(unsigned long)s_trial_wheel_count,
            (unsigned long)s_trial_heading_count,(unsigned long)s_trial_icm_count,
            (unsigned long)s_trial_overflow);
    } else {
        section++;
        return;
    }
    if (App_DebugSendString(line)==1U && ++cursor==count) {
        section++;
        cursor=0U;
    }
}
