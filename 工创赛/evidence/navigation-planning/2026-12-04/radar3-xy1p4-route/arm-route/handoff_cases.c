/* Execute the production application handoffs with hardware/RTOS adapters. */
#include "app_zone2.c"

extern volatile uint32_t checks, failures, first_failure;
#define CHECK(id, condition) do { checks++; if (!(condition)) { failures++; if (!first_failure) first_failure=(id); } } while (0)

TaskHandle_t g_zone2_display_task;
volatile uint32_t g_region_source_departure_first_batch_ms,g_region_source_departure_batch_due_ms;
static TickType_t clock_ms;
static uint32_t display_writes,display_failures,nonzero_batch;
static uint32_t reopened_session;
static ChassisMotorCommand issued[4];

void unexpected_hardware_call(void)
{
    failures++;
    if(!first_failure) first_failure=199U;
    for(;;) {}
}

void vPortEnterCritical(void) {}
void vPortExitCritical(void) {}
TickType_t xTaskGetTickCount(void) { return clock_ms; }
BaseType_t xTaskGenericNotify(TaskHandle_t task,UBaseType_t index,uint32_t value,
    eNotifyAction action,uint32_t *previous)
{
    (void)task;(void)index;(void)value;(void)action;(void)previous;
    return pdPASS;
}
void RadarZoneSwitch_Unlock(void) {}
bool RadarObserver_RequestCompetitionStow(void) { return true; }
uint32_t RegionDispatch_StopActive(void) { return 1U; }
uint32_t ChassisAuto_Zone2Disarm(void) { return 1U; }
uint32_t ChassisAuto_Zone2ReleaseCompleted(uint32_t run,uint32_t session)
{
    return run==ZONE2_RUN_ID && session==s_session;
}
uint32_t ChassisAuto_ReadStatus(ChassisAutoStatus *status)
{
    *status=(ChassisAutoStatus){0};
    status->session=s_session;
    return 1U;
}
uint32_t ChassisAuto_Zone2Begin(uint32_t run,uint32_t previous_session)
{
    reopened_session=previous_session+1U;
    return run==ZONE2_RUN_ID && previous_session==s_session;
}
void ChassisAuto_Zone2Read(ChassisZone2CanStatus *status)
{
    *status=(ChassisZone2CanStatus){0};
    status->session=reopened_session;
    status->power_epoch=s_power_epoch;
}
uint32_t ChassisAuto_Zone2SubmitAt(uint32_t run,uint32_t session,uint32_t generation,
    uint32_t batch_ms,const ChassisMotorCommand commands[4])
{
    uint32_t i;
    (void)session;(void)generation;(void)batch_ms;
    nonzero_batch=0U;
    for(i=0U;i<4U;i++) { nonzero_batch|=commands[i].speed_raw; issued[i]=commands[i]; }
    return run==ZONE2_RUN_ID;
}
uint32_t Screen_ShowTaskCode(const char *code)
{
    display_writes++;
    return FieldMap_TaskCodeValid(code) && display_writes>display_failures ? SCREEN_OK : SCREEN_TIMEOUT;
}
uint32_t Screen_ShowResult(uint32_t grabs,uint32_t placements)
{
    (void)grabs;(void)placements;
    return SCREEN_OK;
}


bool RadarObserver_GetMap(uint32_t run,RadarObserverMap *out)
{
    if(run!=s_schedule.run_id)return false;
    *out=(RadarObserverMap){.identity=s_schedule.map.context,.occupied_mask=s_schedule.map.occupied_mask,.valid=1};
    return true;
}
void RadarObserver_Cancel(void) {}

static void fixture_motion(void)
{
    s_section=s_generation=s_endpoint_recovery=0U;
    s_section_ms=1000U;
    s_second_turn_released=s_rolling_turn_tail=0U;
    s_radar_stow_requested=1U;s_radar_first_motion_pending=0U;
    s_correction=(FusionMotionVector){8.0f,-5.0f,0.0f};
    memset(&s_schedule,0,sizeof(s_schedule));
    s_schedule.leg=3U;
    s_schedule.route.visited_mask=1U;
    s_schedule.route.completed_legs=1U;
    s_schedule.session=s_session=7U;
    g_zone2_phase=ZONE2_TRACK;
    memset(&s_trajectory,0,sizeof(s_trajectory));
    s_live_map_yaw_rate_dps=0.0f;
    s_live_heading_angle_ms=s_live_heading_rate_ms=1900U;
}

static void fixture_turn(void)
{
    fixture_motion();
    s_trajectory.section_count=2U;
    s_trajectory.sections[0]=(Zone2MotionSection){1000U,0U,1U,0U,0.0f,ZONE2_RADAR_STATIONARY_TURN};
    s_trajectory.sections[1]=(Zone2MotionSection){1000U,1U,1U,1U,0.0f,0U};
    s_trajectory.spans[0]=(Zone2MotionSpan){1000U,SPAN_TURN,0U,
        {.turn={{240.0f,240.0f},0.0f,90.0f*ZONE2_DEG_TO_RAD}}};
    s_trajectory.spans[1]=(Zone2MotionSpan){1000U,SPAN_LINE,0U,
        {.line={{240.0f,240.0f},{240.0f,440.0f},0.0f,200.0f,0.0f,0.20f,0.20f,90.0f*ZONE2_DEG_TO_RAD}}};
}

static void handoff(void)
{
    ChassisZone2CanStatus can={.next_batch_ms=2080U,.ack_generation=3U,.ack_mask=15U,.tx_complete_mask=15U};
    FusionObservation pose={.now_ms=2000U,.sample_ms=2000U,.position={251.0f,232.0f},.heading_deg=85.0f};
    uint32_t variant;
    for(variant=0;variant<6;variant++) {
        fixture_turn();
        s_generation=3U;
        s_proposed=(FusionMotionVector){8.0f,-5.0f,0.0f};
        s_live_map_heading_deg=variant==1U?88.99f:89.0f;
        s_live_map_yaw_rate_dps=variant==2U?1.51f:1.5f;
        s_live_heading_angle_ms=variant==3U?1000U:1900U;
        s_live_heading_rate_ms=variant==4U?1000U:1900U;
        can.ack_mask=variant==5U?7U:15U;
        nonzero_batch=0U;
        motion_batch(&can,&pose);
        CHECK(201U,s_section==(variant==0U));
        CHECK(202U,!s_rolling_turn_tail);
        CHECK(203U,g_zone2_phase==(variant==5U?ZONE2_FAILED:ZONE2_TRACK));
        if(variant>0U && variant<5U) {
            CHECK(204U,nonzero_batch && s_proposed.x==0.0f && s_proposed.y==0.0f);
            CHECK(205U,issued[0].speed_raw==issued[1].speed_raw &&
                  issued[0].speed_raw==issued[2].speed_raw &&
                  issued[0].speed_raw==issued[3].speed_raw);
        }
    }
}

static void station(void)
{
    ChassisZone2CanStatus can={.next_batch_ms=2080U,.ack_generation=3U,.ack_mask=15U,.tx_complete_mask=15U};
    FusionObservation pose={.now_ms=2000U,.sample_ms=2000U,.position={240.0f,440.0f},.heading_deg=90.0f};
    uint32_t variant;
    for(variant=0;variant<4;variant++) {
        fixture_turn();
        s_section=1U;
        s_live_map_heading_deg=variant%2U?88.99f:89.0f;
        pose.position.y_mm=440.0f+(variant<2U?2.5f:2.51f);
        motion_batch(&can,&pose);
        CHECK(206U,g_zone2_phase==(variant==0U?ZONE2_SECTION_ZERO:ZONE2_TRACK));
        CHECK(207U,(nonzero_batch!=0U)==(variant!=0U));
    }
    for(variant=0;variant<2;variant++) {
        fixture_turn();
        s_section=1U;
        s_live_map_heading_deg=variant?88.99f:89.0f;
        s_station_stop=1U;
        g_zone2_phase=ZONE2_STOP;
        s_power_epoch=3U;
        s_schedule.phase=ZONE2_SCHEDULE_ACTIVE;
        s_schedule.run_id=ZONE2_RUN_ID;s_schedule.start_id=2U;s_schedule.layout_id=1U;
        s_schedule.map.valid=1U;
        s_schedule.map.context=(RadarObserverMapIdentity){ZONE2_RUN_ID,2,1,1,1,2,1,2};
        s_schedule.plan.input.identity=(FusionIdentity){ZONE2_RUN_ID,2,2,1,4,0};
        s_schedule.geometry.config.max_age_ms=200U;
        pose.identity=s_schedule.plan.input.identity;
        pose.valid=1U;pose.feedback_source=FUSION_MEASURED_FEEDBACK;
        pose.position.y_mm=445.0f;
        can.session=s_session;
        advance_after_stop(&can,&pose,2000U);
        CHECK(208U,s_endpoint_recovery==variant);
        CHECK(209U,s_schedule.leg==(variant?3U:4U));
    }
}

void competition_handoff_cases(void)
{
    handoff();
    station();
}
