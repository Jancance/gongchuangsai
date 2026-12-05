#include <stdio.h>
#include <math.h>
#include <string.h>
#include "app_entry.h"
#include "heading_controller.h"
#include "heading_source.h"
#include "icm45686_raw.h"
#include "chassis_load_diag.h"

enum {
    TRIAL_IDLE, TRIAL_PRIMING, TRIAL_SETUP, TRIAL_ACTIVE, TRIAL_STOPPING, TRIAL_FINISHED
};
enum {
    TRIAL_OK, TRIAL_CANCELLED, TRIAL_PREFLIGHT, TRIAL_OPTIONS, TRIAL_HEADING,
    TRIAL_COMMAND, TRIAL_CAN
};
enum { TRIAL_RUN_ID=1U, TRIAL_PREPARE_MS=5000U, TRIAL_HWT_AGE_MS=100U };

#if !VEHICLE_SPEED_TRIAL160_VM_SETUP_ONLY
/* 80 ms wheel-speed averages use per-wheel 0/20/40/60 ms offsets. */
static const uint16_t s_trial_rpm[][4] = {
#if APP_STRAIGHT_DEBUG_ACTIVE
/* Nominal 2100 mm straight debug references. */
#if APP_SPEED_TRIAL160_DIRECTION == 2U && VEHICLE_SPEED_TRIAL160_LEFT_SOFT_ACCEL
/* Left straight trial at 1400 mm/s with the softer braking reference. */
    {  1,  2,  3,  4}, {  6,  8, 11, 14}, { 17, 20, 24, 28},
    { 32, 37, 42, 48}, { 53, 60, 66, 73}, { 80, 87, 95,103},
    {110,118,126,134}, {142,150,158,166}, {174,182,189,197},
    {205,213,221,229}, {237,245,252,260}, {267,275,281,288},
    {294,300,305,310}, {315,319,323,327}, {331,334,337,339},
    {341,343,344,346}, {346,347,347,347}, {347,347,347,347},
    {347,347,347,347}, {347,347,347,346}, {345,343,342,339},
    {336,333,329,325}, {321,316,310,304}, {298,291,284,277},
    {269,260,252,243}, {234,226,217,208}, {200,191,182,174},
    {165,156,148,139}, {130,122,113,104}, { 96, 87, 79, 71},
    { 63, 56, 49, 43}, { 37, 32, 27, 22}, { 18, 14, 11,  8},
    {  6,  4,  2,  1}, {  0,  0,  0,  0}, {  0,  0,  0,  0},
    {  0,  0,  0,  0},
#elif APP_SPEED_TRIAL160_DIRECTION == 3U
/* Right 1400 mm/s with a soft acceleration ramp and brake tail. */
    {  1,  2,  4,  6}, {  8, 11, 14, 18}, { 22, 27, 32, 37},
    { 43, 49, 56, 63}, { 71, 79, 87, 96}, {104,113,122,130},
    {139,148,156,165}, {174,182,191,200}, {208,217,226,234},
    {243,252,260,269}, {277,284,291,298}, {304,310,316,321},
    {325,329,333,336}, {339,342,343,345}, {346,347,347,347},
    {347,347,347,347}, {347,347,347,347}, {347,347,347,347},
    {347,347,347,347}, {347,347,347,347}, {347,347,346,345},
    {342,338,334,328}, {319,313,305,295}, {283,273,262,252},
    {241,230,219,209}, {197,187,176,166}, {154,143,133,122},
    {115,104, 95, 85}, { 81, 72, 63, 56}, { 50, 45, 38, 33},
    { 27, 22, 18, 14}, { 11,  8,  6,  4}, {  3,  2,  1,  0},
    {  0,  0,  0,  0}, {  0,  0,  0,  0},
#else
    {  3,  5,  9, 14}, { 19, 26, 34, 43}, { 52, 63, 75, 87},
    { 99,112,124,136}, {149,161,174,186}, {198,211,223,236},
    {248,260,273,285}, {298,310,322,334}, {344,354,363,371},
    {378,383,388,392}, {394,396,397,397}, {397,397,397,397},
    {397,397,397,397}, {397,397,397,397},
#if APP_SPEED_TRIAL160_DIRECTION == 0U
/* Forward 1600 mm/s reference with a softer low-speed brake tail. */
    {397,397,397,397}, {396,396,394,392}, {390,386,382,378},
    {370,364,357,350}, {339,330,320,310}, {299,288,277,266},
    {256,245,234,223}, {212,201,190,179}, {168,157,146,135},
    {125,114,104, 94}, { 85, 76, 67, 60}, { 53, 47, 39, 34},
    { 28, 25, 19, 15}, { 12,  9,  7,  5}, {  4,  2,  2,  1},
    {  1,  0,  0,  0}, {  0,  0,  0,  0}, {  0,  0,  0,  0},
#elif APP_SPEED_TRIAL160_DIRECTION == 1U
/* Reverse soft braking, from straight210-reverse-soft-brake/precheck.m. */
    {397,396,395,394}, {392,389,386,383}, {379,375,370,364},
    {359,352,345,338}, {330,322,313,303}, {294,284,274,264},
    {254,244,234,224}, {215,205,195,185}, {175,165,155,145},
    {135,125,115,105}, { 96, 86, 77, 69}, { 61, 53, 46, 40},
    { 34, 28, 23, 19}, { 15, 11,  8,  6}, {  4,  2,  1,  0},
    {  0,  0,  0,  0}, {  0,  0,  0,  0},
#else
    {397,397,397,397},
    {397,397,397,397}, {396,395,393,390}, {386,381,375,368},
    {360,351,341,329}, {318,305,293,281}, {268,256,243,231},
    {219,206,194,181}, {169,157,144,132}, {119,107, 95, 82},
    { 70, 59, 49, 39}, { 31, 23, 17, 12}, {  7,  4,  2,  1},
    {  0,  0,  0,  0}, {  0,  0,  0,  0},
#endif
#endif
#else
#if (APP_SPEED_TRIAL160_DIRECTION == 2U || APP_SPEED_TRIAL160_DIRECTION == 3U) && VEHICLE_SPEED_TRIAL_LATERAL_PEAK120
    {  1,  1,  2,  3},{  5,  6,  8, 11},{ 13, 16, 19, 22},
    { 25, 29, 33, 37},{ 42, 46, 51, 57},{ 62, 68, 74, 80},
    { 86, 92, 98,104},{111,117,123,129},{135,141,147,154},
    {160,166,172,178},{184,190,197,203},{209,215,221,227},
    {233,238,243,248},{253,258,262,266},{270,273,276,279},
    {282,284,286,288},{290,291,293,293},{294,295,295,294},
    {294,293,292,291},{290,288,286,283},{281,278,275,271},
    {267,263,259,254},{249,244,239,233},{227,221,214,208},
    {201,194,188,181},{174,168,161,154},{147,141,134,127},
    {121,114,107,101},{ 94, 87, 80, 74},{ 68, 62, 56, 51},
    { 45, 41, 36, 32},{ 28, 24, 20, 17},{ 14, 11,  9,  7},
    {  5,  4,  2,  1},{  1,  0,  0,  0},{  0,  0,  0,  0},
    #elif APP_SPEED_TRIAL160_DIRECTION == 2U && VEHICLE_SPEED_TRIAL160_LEFT_SOFT_ACCEL
    {  1,  3,  4,  7}, {  9, 12, 16, 20}, { 25, 30, 36, 42},
    { 49, 56, 64, 72}, { 81, 90, 99,109}, {119,129,139,149},
    {159,169,179,189}, {198,208,218,228}, {238,248,258,268},
    {278,288,297,307}, {316,325,333,341}, {348,355,361,367},
    {372,376,381,384}, {388,390,393,394}, {397,397,397,397},
#else
    {  3,  5,  9, 14}, { 19, 26, 34, 43}, { 52, 63, 75, 87},
    { 99,112,124,136}, {149,161,174,186}, {198,211,223,236},
    {248,260,273,285}, {298,310,322,334}, {344,354,363,371},
    {378,383,388,392}, {394,396,397,397}, {397,397,397,397},
    {397,397,397,396},
#endif
#if !(APP_SPEED_TRIAL160_DIRECTION >= 2U && VEHICLE_SPEED_TRIAL_LATERAL_PEAK120)
    {394,392,388,383}, {378,371,363,354},
    {344,334,322,310}, {298,285,273,260}, {248,236,223,211},
    {198,186,174,161}, {149,136,124,112}, { 99, 87, 75, 63},
    { 52, 43, 34, 26}, { 19, 14,  9,  5}, {  3,  1,  0,  0},
    {  0,  0,  0,  0}
#endif
#endif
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

static SpeedTrialCommand s_trial_commands[192];
static SpeedTrialWheel s_trial_wheels[160];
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
#if APP_STRAIGHT_DEBUG_ACTIVE
#define STRAIGHT_GAIN(name) {VEHICLE_STRAIGHT_##name##_P, VEHICLE_STRAIGHT_##name##_D}
static const float s_trial_default_gains[4][2] = {
    STRAIGHT_GAIN(FORWARD), STRAIGHT_GAIN(REVERSE),
    STRAIGHT_GAIN(LEFT), STRAIGHT_GAIN(RIGHT)
};
#undef STRAIGHT_GAIN
static float s_trial_kp, s_trial_kd;
static uint32_t s_trial_gain_set, s_trial_vofa_result, s_trial_target_valid;
static uint32_t s_trial_rearmed;
typedef struct {
    uint32_t reply_ms;
    uint8_t address, flags;
} SpeedTrialStatus;
enum { TRIAL_STATUS_CAPACITY=96U };
static SpeedTrialStatus s_trial_status[TRIAL_STATUS_CAPACITY];
static uint32_t s_trial_status_count, s_trial_status_next, s_trial_status_seen[4];
#endif
#endif
static volatile uint32_t s_trial_start_request, s_trial_cancel_request;
static volatile uint32_t s_trial_export_ready;
static ChassisZone2CanStatus s_trial_terminal;
static uint32_t s_trial_hold_log_ms, s_trial_hold_final_logged;

void AppChassis_SpeedTrialKey(void)
{
#if APP_STRAIGHT_DEBUG_ACTIVE && !VEHICLE_SPEED_TRIAL160_VM_SETUP_ONLY
    taskENTER_CRITICAL();
    if (s_trial_phase==TRIAL_FINISHED || s_trial_phase==TRIAL_STOPPING) {
        taskEXIT_CRITICAL();
        return;
    }
#endif
    if (s_trial_start_request) s_trial_cancel_request=1U;
    else s_trial_start_request=1U;
#if APP_STRAIGHT_DEBUG_ACTIVE && !VEHICLE_SPEED_TRIAL160_VM_SETUP_ONLY
    taskEXIT_CRITICAL();
#endif
}

#if !VEHICLE_SPEED_TRIAL160_VM_SETUP_ONLY
static uint32_t SpeedTrial_Heading(uint32_t now,AppHeadingSource *heading)
{
    return App_HeadingSourceRead(heading) && heading->healthy &&
        App_HeadingFrameAge(heading,now,1U)<=TRIAL_HWT_AGE_MS &&
        App_HeadingFrameAge(heading,now,2U)<=TRIAL_HWT_AGE_MS;
}
#if APP_STRAIGHT_DEBUG_ACTIVE
/* Parse a nonnegative decimal with at most three fractional places. */
static uint32_t SpeedTrial_ParseGain(const char **cursor, float *gain)
{
    const char *p=*cursor;
    uint32_t whole=0U, fraction=0U, scale=1U;
    if (*p<'0' || *p>'9') return 0U;
    do {
        whole=10U*whole+(uint32_t)(*p++-'0');
        if (whole>10U) return 0U;
    } while (*p>='0' && *p<='9');
    if (*p=='.') {
        p++;
        if (*p<'0' || *p>'9') return 0U;
        do {
            if (scale==1000U) return 0U;
            fraction=10U*fraction+(uint32_t)(*p++-'0');
            scale*=10U;
        } while (*p>='0' && *p<='9');
    }
    if (whole==10U && fraction) return 0U;
    *gain=(float)whole+(float)fraction/(float)scale;
    *cursor=p;
    return 1U;
}

void AppChassis_SpeedTrialVofaByte(uint8_t byte)
{
    static char line[32];
    static uint32_t length, discarded;
    const char *value=line+3;
    float kp, kd;
    uint32_t valid;
    if (byte!='\r' && byte!='\n') {
        if (length>=sizeof(line)-1U || byte<32U || byte>126U) discarded=1U;
        if (!discarded) line[length++]=(char)byte;
        return;
    }
    if (!length && !discarded) return;
    line[length]='\0';
    valid=!discarded && strncmp(line,"PD,",3)==0 &&
        SpeedTrial_ParseGain(&value,&kp) && *value++==',' &&
        SpeedTrial_ParseGain(&value,&kd) && *value=='\0';
    length=discarded=0U;
    taskENTER_CRITICAL();
    if (!valid) s_trial_vofa_result=3U;
    else if (s_trial_start_request || g_vm_test_request || g_chassis_auto_active)
        s_trial_vofa_result=2U;
    else {
        s_trial_kp=kp;
        s_trial_kd=kd;
        s_trial_gain_set=1U;
        s_trial_vofa_result=1U;
    }
    taskEXIT_CRITICAL();
}

static uint32_t SpeedTrial_VofaTelemetry(uint32_t now)
{
    static uint32_t last;
    AppHeadingSource heading;
    char line[128];
    float target, kp, kd;
    uint32_t locked, result;
    int n;
    if (now-last<40U || !SpeedTrial_Heading(now,&heading)) return 0U;
    last=now;
    taskENTER_CRITICAL();
    locked=s_trial_target_valid;
    target=locked ? s_trial_target_yaw : heading.yaw_deg;
    kp=s_trial_gain_set ? s_trial_kp : s_trial_default_gains[APP_SPEED_TRIAL160_DIRECTION][0];
    kd=s_trial_gain_set ? s_trial_kd : s_trial_default_gains[APP_SPEED_TRIAL160_DIRECTION][1];
    result=s_trial_vofa_result;
    taskEXIT_CRITICAL();
    n=snprintf(line,sizeof(line),"straight:%.3f,%.3f,%.3f,%.3f,%.3f,%u,%u\r\n",
        (double)target,(double)heading.yaw_deg,
        (double)HeadingController_ErrorDeg(target,heading.yaw_deg),
        (double)kp,(double)kd,(unsigned)result,(unsigned)locked);
    return n>0 && (uint32_t)n<sizeof(line) && App_DebugSendString(line);
}
#endif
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
static void SpeedTrial_Drive(const ChassisZone2CanStatus *status,uint32_t now)
{
    /* Submit the existing STOP only after the final zero batch is acknowledged. */
    const uint32_t batch_count=sizeof(s_trial_rpm)/sizeof(s_trial_rpm[0]);
    ChassisMotorCommand commands[4];
    AppHeadingSource heading;
    uint32_t i, profile;
    int32_t trim=0;
#if APP_STRAIGHT_DEBUG_ACTIVE && (APP_SPEED_TRIAL160_DIRECTION == 0U || \
    APP_SPEED_TRIAL160_DIRECTION == 3U || \
    (APP_SPEED_TRIAL160_DIRECTION == 2U && VEHICLE_SPEED_TRIAL160_LEFT_SOFT_ACCEL))
    int32_t path_rpm=0;
#endif
    if (!status->ready) return;
    if (s_trial_index==batch_count && status->zero_confirmed) {
        SpeedTrial_Stop(TRIAL_OK);
        return;
    }
    if (!SpeedTrial_Heading(now,&heading)) {
        SpeedTrial_Stop(TRIAL_HEADING);
        return;
    }
    s_trial_record=1U;
    profile=s_trial_index<batch_count && (s_trial_index || status->zero_confirmed);
    if (profile) {
        uint32_t limit=APP_SPEED_TRIAL160_HEADING_MAX_RPM;
        float correction, heading_error;
#if APP_STRAIGHT_DEBUG_ACTIVE
        const float kp=s_trial_gain_set ? s_trial_kp : s_trial_default_gains[APP_SPEED_TRIAL160_DIRECTION][0];
        const float kd=s_trial_gain_set ? s_trial_kd : s_trial_default_gains[APP_SPEED_TRIAL160_DIRECTION][1];
        if (!(kp >= 0.0f && kp <= 10.0f) || !(kd >= 0.0f && kd <= 10.0f)) {
            SpeedTrial_Stop(TRIAL_PREFLIGHT);
            return;
        }
#else
        float kp=APP_SPEED_TRIAL160_HEADING_KP_RPM_PER_DEG;
        float kd=APP_SPEED_TRIAL160_HEADING_KD_RPM_PER_DPS;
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
#endif
        if (s_trial_index==0U) {
            s_trial_target_yaw=heading.yaw_deg;
#if APP_STRAIGHT_DEBUG_ACTIVE
            s_trial_target_valid=1U;
#endif
        }
        for (i=0U;i<4U;i++)
            if (s_trial_rpm[s_trial_index][i]<limit) limit=s_trial_rpm[s_trial_index][i];
        heading_error=HeadingController_ErrorDeg(s_trial_target_yaw,heading.yaw_deg);
        correction=kp*heading_error-kd*heading.rate_dps;
#if APP_STRAIGHT_DEBUG_ACTIVE && (APP_SPEED_TRIAL160_DIRECTION == 0U || \
    APP_SPEED_TRIAL160_DIRECTION == 3U || \
    (APP_SPEED_TRIAL160_DIRECTION == 2U && VEHICLE_SPEED_TRIAL160_LEFT_SOFT_ACCEL))
        /* Keep translation aligned to the starting heading. */
        {
            const uint16_t *base=s_trial_rpm[s_trial_index];
            float mean_rpm=0.25f*(float)(base[0]+base[1]+base[2]+base[3]);
            float offset=mean_rpm*sinf(heading_error*0.01745329252f);
            if (APP_SPEED_TRIAL160_DIRECTION==2U) offset=-offset;
            path_rpm=(int32_t)(offset+(offset<0.0f ? -0.5f : 0.5f));
        }
#endif
#if APP_SPEED_TRIAL160_DIRECTION == 2U && VEHICLE_SPEED_TRIAL160_LEFT_SOFT_ACCEL && VEHICLE_SPEED_TRIAL160_LEFT_YAW_FEEDFORWARD && !VEHICLE_SPEED_TRIAL_LATERAL_PEAK120 && !APP_STRAIGHT_DEBUG_ACTIVE
        /* Batches 7-11 counter the repeatable left yaw before it builds. */
        if (s_trial_index>=6U && s_trial_index<=10U) {
            correction-=(s_trial_index==6U || s_trial_index==10U) ? 1.5f : 3.0f;
        }
#elif APP_SPEED_TRIAL160_DIRECTION == 2U && VEHICLE_SPEED_TRIAL160_LEFT_SOFT_ACCEL && VEHICLE_SPEED_TRIAL160_LEFT_EARLY_DAMPING && !VEHICLE_SPEED_TRIAL_LATERAL_PEAK120 && !APP_STRAIGHT_DEBUG_ACTIVE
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
        int32_t rpm=profile ? s_trial_rpm[s_trial_index][i] : 0;
        /* Positive yaw slows the left wheels and speeds up the right wheels. */
        rpm+=((i&1U)^reverse) ? trim : -trim;
        commands[i].address=(uint8_t)(i+1U);
        commands[i].direction=(uint8_t)(g_chassis_forward_direction[i]^reverse);
        commands[i].speed_raw=(uint16_t)rpm;
    }
#if APP_STRAIGHT_DEBUG_ACTIVE && (APP_SPEED_TRIAL160_DIRECTION == 0U || \
    APP_SPEED_TRIAL160_DIRECTION == 3U || \
    (APP_SPEED_TRIAL160_DIRECTION == 2U && VEHICLE_SPEED_TRIAL160_LEFT_SOFT_ACCEL))
    if (path_rpm) {
        /* For 1400 mm/s lateral motion the reference peaks at 347 RPM. */
        const int32_t cap=APP_SPEED_TRIAL160_DIRECTION==0U ? (int32_t)APP_SPEED_TRIAL160_MAX_RPM :
            347+(int32_t)APP_SPEED_TRIAL160_HEADING_MAX_RPM;
        int32_t low=-cap, high=cap;
        for (i=0U;i<4U;i++) {
            int32_t rpm=(int32_t)commands[i].speed_raw;
            uint32_t opposing=(i==1U || i==2U) ^ (APP_SPEED_TRIAL160_DIRECTION==3U);
            int32_t minimum=opposing ? rpm-cap : -rpm;
            int32_t maximum=opposing ? rpm : cap-rpm;
            if (minimum>low) low=minimum;
            if (maximum<high) high=maximum;
        }
        if (path_rpm<low) path_rpm=low;
        if (path_rpm>high) path_rpm=high;
        for (i=0U;i<4U;i++) {
            int32_t rpm=(int32_t)commands[i].speed_raw;
            uint32_t opposing=(i==1U || i==2U) ^ (APP_SPEED_TRIAL160_DIRECTION==3U);
            rpm+=opposing ? -path_rpm : path_rpm;
            commands[i].speed_raw=(uint16_t)rpm;
        }
    }
#endif
    if (ChassisAuto_Zone2SubmitAt(TRIAL_RUN_ID,status->session,status->ack_generation+1U,
                                status->next_batch_ms,commands)) {
        for (i=0U;i<4U;i++) s_trial_pending_commands[i]=commands[i];
        s_trial_command_slot=status->next_batch_ms;
        s_trial_command_mask=0U;
        if (profile) s_trial_index++;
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
#if APP_STRAIGHT_DEBUG_ACTIVE && !VEHICLE_SPEED_TRIAL160_VM_SETUP_ONLY
        if (s_trial_reason==TRIAL_OK) {
            if (!s_trial_rearmed)
                s_trial_rearmed=ChassisAuto_StraightRearmCompleted(s_trial_terminal.session);
            if (s_trial_rearmed && !s_trial_export_ready &&
                !g_rtos_fault && !g_safety_fault && !g_can_ctrl_fault_latched) {
                taskENTER_CRITICAL();
                s_trial_command_count=s_trial_wheel_count=s_trial_heading_count=s_trial_icm_count=0U;
                s_trial_command_mask=s_trial_command_slot=s_trial_overflow=0U;
                memset(s_trial_wheel_ms,0,sizeof(s_trial_wheel_ms));
                s_trial_hwt_sequence=s_trial_icm_sequence=0U;
                s_trial_status_count=s_trial_status_next=0U;
                s_trial_index=s_trial_record=s_trial_rearmed=0U;
                s_trial_cancel_request=s_trial_start_request=0U;
                s_trial_target_valid=s_trial_vofa_result=0U;
                s_trial_phase=TRIAL_IDLE;
                taskEXIT_CRITICAL();
            }
        }
#else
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
#endif
        return;
    }
#if APP_STRAIGHT_DEBUG_ACTIVE && !VEHICLE_SPEED_TRIAL160_VM_SETUP_ONLY
    {
        uint32_t i;
        for (i=0U;i<4U;i++) {
            uint32_t count=g_can_poll_count[i];
            if (s_trial_phase!=TRIAL_IDLE && count!=s_trial_status_seen[i]) {
                SpeedTrialStatus *event=&s_trial_status[s_trial_status_next];
                event->address=(uint8_t)(i+1U);
                event->flags=(uint8_t)g_can_poll_flags[i];
                event->reply_ms=(uint32_t)g_can_poll_tick[i]*portTICK_PERIOD_MS;
                s_trial_status_next=(s_trial_status_next+1U)%TRIAL_STATUS_CAPACITY;
                if (s_trial_status_count<TRIAL_STATUS_CAPACITY) s_trial_status_count++;
                else s_trial_overflow|=16U;
            }
            s_trial_status_seen[i]=count;
        }
    }
#endif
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
            ChassisAuto_Zone2Begin(TRIAL_RUN_ID,g_chassis_auto_session))
            s_trial_phase=TRIAL_ACTIVE;
    } else if (s_trial_phase==TRIAL_ACTIVE) {
        if (status.cause || !g_chassis_auto_active || !g_vm_test_request || g_chassis_auto_cut_vm)
            SpeedTrial_Stop(TRIAL_CAN);
        else SpeedTrial_Drive(&status,now);
    }
#endif
    if (s_trial_phase==TRIAL_STOPPING && !g_chassis_auto_active) {
        if (s_trial_reason==TRIAL_OK && (!status.wheel_quiet || status.cause)) s_trial_reason=TRIAL_CAN;
#if APP_STRAIGHT_DEBUG_ACTIVE && !VEHICLE_SPEED_TRIAL160_VM_SETUP_ONLY
        (void)ChassisAuto_Zone2Disarm();
#else
        if (s_trial_reason!=TRIAL_OK) (void)ChassisAuto_Zone2Disarm();
#endif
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
#if APP_STRAIGHT_DEBUG_ACTIVE && !VEHICLE_SPEED_TRIAL160_VM_SETUP_ONLY
    static uint32_t status_cursor, fault_sent;
#if APP_SPEED_TRIAL160_DIRECTION == 0U || (APP_SPEED_TRIAL160_DIRECTION == 2U && VEHICLE_SPEED_TRIAL160_LEFT_SOFT_ACCEL)
    static uint32_t load_cursor;
#endif
#endif
    char line[192];
    uint32_t count, now;
    ChassisZone2CanStatus hold, terminal;
    now=(uint32_t)xTaskGetTickCount()*portTICK_PERIOD_MS;
#if APP_STRAIGHT_DEBUG_ACTIVE && !VEHICLE_SPEED_TRIAL160_VM_SETUP_ONLY
    if (SpeedTrial_VofaTelemetry(now))
        return;
#endif
    if (!s_trial_export_ready || section>6U) return;
    __DMB();
    taskENTER_CRITICAL();
    terminal=s_trial_terminal;
    taskEXIT_CRITICAL();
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
#if APP_STRAIGHT_DEBUG_ACTIVE && !VEHICLE_SPEED_TRIAL160_VM_SETUP_ONLY
        if (s_trial_reason!=TRIAL_OK && !fault_sent) {
            ChassisAutoFaultDiagnostic fault;
            ChassisAuto_ReadFaultDiagnostic(&fault);
            (void)snprintf(line,sizeof(line),"T160_F,%lu,%lu,%lu,%lu,%lu,%lu\r\n",
                (unsigned long)fault.tick_ms,(unsigned long)fault.state,
                (unsigned long)terminal.cause,(unsigned long)fault.reason,
                (unsigned long)fault.address,(unsigned long)fault.io_result);
            if (App_DebugSendString(line)==1U) fault_sent=1U;
            return;
        }
        if (status_cursor<s_trial_status_count) {
            uint32_t oldest=s_trial_status_next+TRIAL_STATUS_CAPACITY-s_trial_status_count;
            const SpeedTrialStatus *event=&s_trial_status[(oldest+status_cursor)%TRIAL_STATUS_CAPACITY];
            (void)snprintf(line,sizeof(line),"T160_S,%u,%lu,%u\r\n",
                (unsigned)event->address,(unsigned long)event->reply_ms,(unsigned)event->flags);
            if (App_DebugSendString(line)==1U) status_cursor++;
            return;
        }
#if APP_SPEED_TRIAL160_DIRECTION == 0U || (APP_SPEED_TRIAL160_DIRECTION == 2U && VEHICLE_SPEED_TRIAL160_LEFT_SOFT_ACCEL)
        {
            ChassisLoadRecord sample;
            ChassisLoadStatistics load;
            while (ChassisLoad_Read(load_cursor,&sample,&load) && load.session==terminal.session) {
                uint32_t address=sample.address_kind&15U;
                if ((sample.address_kind>>4)==CHASSIS_LOAD_SAMPLE && address<=2U && sample.result==1U) {
                    (void)snprintf(line,sizeof(line),"T160_L,%u,%lu,%d,%u,%u,%u\r\n",
                        (unsigned)address,(unsigned long)sample.tick_ms,(int)sample.actual_decirpm,
                        (unsigned)sample.phase_ma,(unsigned)sample.bus_mv,(unsigned)((sample.faults>>2)&0x0CU));
                    if (App_DebugSendString(line)==1U) load_cursor++;
                    return;
                }
                load_cursor++;
            }
        }
#endif
#endif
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
    } else if (section==6U) {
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
#if APP_STRAIGHT_DEBUG_ACTIVE && !VEHICLE_SPEED_TRIAL160_VM_SETUP_ONLY
        if (section==7U) {
            status_cursor=fault_sent=0U;
#if APP_SPEED_TRIAL160_DIRECTION == 0U || (APP_SPEED_TRIAL160_DIRECTION == 2U && VEHICLE_SPEED_TRIAL160_LEFT_SOFT_ACCEL)
            load_cursor=0U;
#endif
            section=0U;
            s_trial_export_ready=0U;
        }
#endif
    }
}
