/* Execute the production application handoffs with hardware/RTOS adapters. */
#include "app_zone2.c"

extern volatile uint32_t checks, failures, first_failure;
#define CHECK(id, condition) do { checks++; if (!(condition)) { failures++; if (!first_failure) first_failure=(id); } } while (0)

TaskHandle_t g_zone2_display_task;
volatile uint32_t g_region_source_departure_first_batch_ms,g_region_source_departure_batch_due_ms;
static TickType_t clock_ms;
static uint32_t display_writes,display_failures,nonzero_batch;
static uint32_t reopened_session;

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
    for(i=0U;i<4U;i++) nonzero_batch|=commands[i].speed_raw;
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

static void qr_cases(void)
{
    const char task[]="123+231+321+123";
    uint32_t variant;
    for(variant=0U;variant<6U;variant++) {
        FusionObservation pose={0};
        const float y=variant%2U?350.0f:300.0f;
        const uint32_t receipt=variant<4U?1030U:1050U;
        memset(&s_mission,0,sizeof(s_mission));
        memset(&s_schedule,0,sizeof(s_schedule));
        s_qr_window_known=s_qr_window_open=s_qr_retried=0U;
        s_qr_pending_code[0]=0;
        s_schedule.phase=ZONE2_SCHEDULE_ACTIVE;
        s_schedule.route.qr_edge=1U;
        s_schedule.route.reference.points[0]=(FusionPoint){1000.0f,y};
        s_schedule.route.reference.points[1]=(FusionPoint){1200.0f,y};
        g_zone2_phase=ZONE2_TRACK;
        pose.heading_deg=90.0f;pose.position=(FusionPoint){1420.0f,y};
        pose.sample_ms=pose.now_ms=1000U;
        observe_qr_edge(&pose);
        CHECK(101U,s_qr_window_open && s_qr_window_last==1000U);
        if(variant<2U || variant>=4U) {
            clock_ms=receipt;
            AppZone2_OfferTaskCode(task,1010U,receipt);
            CHECK(102U,s_qr_pending_code[0] && !s_mission.task_code[0]);
        }
        pose.position.x_mm=1460.0f;pose.sample_ms=pose.now_ms=1080U;
        observe_qr_edge(&pose);
        CHECK(103U,!s_qr_window_open && s_qr_window_last==1040U && !s_qr_pending_code[0]);
        if(variant==2U || variant==3U) {
            clock_ms=1100U;
            AppZone2_OfferTaskCode(task,1010U,receipt);
        }
        CHECK(104U,(s_mission.task_code[0]!=0)==(variant<4U));
    }
    latch_task_code(task,1030U);
    display_writes=0U;display_failures=1U;
    AppZone2_DisplayTaskCode();
    CHECK(105U,display_writes==1U && s_mission.display_pending==1U);
    AppZone2_DisplayTaskCode();
    AppZone2_DisplayTaskCode();
    CHECK(106U,display_writes==2U && !s_mission.display_pending);
    latch_task_code(task,1030U);
    display_writes=0U;display_failures=3U;
    AppZone2_DisplayTaskCode();
    AppZone2_DisplayTaskCode();
    AppZone2_DisplayTaskCode();
    CHECK(107U,display_writes==2U && !s_mission.display_pending);
}

static void motion_fixture(void)
{
    s_section=s_generation=s_endpoint_recovery=0U;
    s_section_ms=1000U;
    s_second_turn_released=s_rolling_turn_tail=0U;
    s_radar_stow_requested=1U;s_radar_first_motion_pending=0U;
    s_correction=(FusionMotionVector){0};
    s_schedule.leg=3U;
    g_zone2_phase=ZONE2_TRACK;
    memset(&s_trajectory,0,sizeof(s_trajectory));
    s_live_map_yaw_rate_dps=0.0f;
}

static void turning_cases(void)
{
    ChassisZone2CanStatus can={0};
    FusionObservation pose={0};
    uint32_t variant;
    can.next_batch_ms=2000U;
    pose.now_ms=pose.sample_ms=1700U;
    pose.position=(FusionPoint){240.0f,240.0f};
    for(variant=0U;variant<3U;variant++) {
        motion_fixture();
        s_trajectory.section_count=2U;
        s_trajectory.sections[0]=(Zone2MotionSection){1000U,0U,1U,0U,0.0f,1U};
        s_trajectory.sections[1]=(Zone2MotionSection){1000U,1U,1U,1U,0.0f,0U};
        s_trajectory.spans[0]=(Zone2MotionSpan){1000U,SPAN_TURN,0U,
            {.turn={{240.0f,240.0f},0.0f,90.0f*ZONE2_DEG_TO_RAD}}};
        s_trajectory.spans[1]=(Zone2MotionSpan){1000U,SPAN_LINE,0U,
            {.line={{240.0f,240.0f},{240.0f,440.0f},0.0f,200.0f,0.0f,0.20f,0.20f,90.0f*ZONE2_DEG_TO_RAD}}};
        s_live_map_heading_deg=s_odom_map_heading_deg=pose.heading_deg=variant==0U?89.5f:88.7f;
        pose.omega_deg_s=s_live_map_yaw_rate_dps=variant==2U?2.0f:0.0f;
        motion_batch(&can,&pose);
        CHECK(108U,g_zone2_phase==(variant==1U?ZONE2_SECTION_ZERO:ZONE2_TRACK));
        CHECK(109U,s_section==(variant==0U?1U:0U));
        CHECK(110U,(nonzero_batch!=0U)==(variant!=1U));
    }
    can.next_batch_ms=1800U;pose.sample_ms=pose.now_ms=1780U;
    for(variant=0U;variant<4U;variant++) {
        uint32_t i;
        const float direction=variant%2U?1.0f:-1.0f;
        const float previous=direction*90.0f;
        motion_fixture();
        s_trajectory.section_count=1U;
        s_trajectory.sections[0]=(Zone2MotionSection){1600U,0U,2U,1U,0.0f,0U};
        for(i=0U;i<2U;i++) {
            Zone2MotionSpan *span=&s_trajectory.spans[i];
            uint32_t j;
            span->kind=SPAN_BLEND;span->duration_ms=800U;
            span->data.blend.start_rad=(float)i*previous*ZONE2_DEG_TO_RAD;
            span->data.blend.delta_rad=previous*ZONE2_DEG_TO_RAD;
            for(j=0U;j<6U;j++)
                span->data.blend.control[j]=(FusionPoint){140.0f+(float)(5U*i+j)*20.0f,240.0f};
        }
        s_live_map_heading_deg=previous-direction*2.0f;
        s_odom_map_heading_deg=pose.heading_deg=previous-direction*(variant<2U?2.0f:2.1f);
        pose.omega_deg_s=s_live_map_yaw_rate_dps=direction*4.0f;
        motion_batch(&can,&pose);
        CHECK(111U,g_zone2_phase==ZONE2_TRACK && nonzero_batch);
        CHECK(112U,s_second_turn_released==(variant<2U));
    }
}

static void return_cases(void)
{
    ChassisZone2CanStatus can={0};
    FusionObservation pose={0};
    uint32_t zone,variant;
    can.next_batch_ms=2000U;pose.sample_ms=pose.now_ms=2000U;
    for(zone=1U;zone<=2U;zone++) {
        const float x=zone==1U?2250.0f:150.0f;
        for(variant=0U;variant<4U;variant++) {
            motion_fixture();
            s_schedule.leg=ZONE2_NAV_LEGS-1U;s_schedule.start_id=(uint8_t)zone;
            s_trajectory.section_count=1U;
            s_trajectory.sections[0]=(Zone2MotionSection){1000U,0U,1U,1U,0.0f,0U};
            s_trajectory.spans[0]=(Zone2MotionSpan){1000U,SPAN_LINE,0U,
                {.line={{x,400.0f},{x,150.0f},0.0f,250.0f,0.0f,0.20f,0.20f,90.0f*ZONE2_DEG_TO_RAD}}};
            pose.position=(FusionPoint){x,variant==1U?152.4f:150.0f};
            s_live_map_heading_deg=s_odom_map_heading_deg=pose.heading_deg=
                variant==0U?91.0f:(variant==3U?90.55f:90.0f);
            motion_batch(&can,&pose);
            CHECK(113U,g_zone2_phase==(variant>=2U?ZONE2_SECTION_ZERO:ZONE2_TRACK));
            CHECK(114U,(nonzero_batch!=0U)==(variant<2U));
        }
    }
}

static void stopped_return_cases(void)
{
    const FusionMotionVector endpoint={150.0f,150.0f,90.0f*ZONE2_DEG_TO_RAD};
    uint32_t variant;
    for(variant=0U;variant<3U;variant++) {
        FusionObservation pose={0};
        ChassisZone2CanStatus can={0};
        motion_fixture();
        g_zone2_phase=ZONE2_STOP;
        s_schedule.leg=ZONE2_NAV_LEGS-1U;
        s_schedule.phase=ZONE2_SCHEDULE_ACTIVE;
        s_trajectory.sections[0].terminal=1U;
        s_session=s_schedule.session=can.session=7U;
        s_power_epoch=3U;
        s_schedule.run_id=s_schedule.plan.input.identity.run_id=ZONE2_RUN_ID;
        s_schedule.map.context.map_generation=s_schedule.plan.input.identity.map_version=8U;
        s_schedule.plan.input.box_count=2U;
        s_schedule.plan.input.boxes[0]=(FusionBox){550.0f,550.0f,650.0f,650.0f};
        s_schedule.plan.input.boxes[1]=variant==2U?(FusionBox){120.0f,120.0f,180.0f,180.0f}:
            (FusionBox){800.0f,800.0f,900.0f,900.0f};
        pose.position=(FusionPoint){150.0f,variant==1U?150.0f:152.4f};
        s_live_map_heading_deg=pose.heading_deg=variant==1U?91.0f:90.0f;
        restart_settled_heading(&can,&pose,&endpoint,3000U);
        CHECK(115U,s_endpoint_recovery==(variant==0U));
        CHECK(116U,g_zone2_phase==(variant==0U?ZONE2_ZERO:ZONE2_STOP));
        CHECK(117U,s_schedule.session==(variant==0U?8U:7U));
    }
}

void competition_handoff_cases(void)
{
    static FusionPlan plan;
    const FusionPoint center={1200.0f,1200.0f};
    const float yaw=90.0f*ZONE2_DEG_TO_RAD;
    uint32_t variant;
    qr_cases();
    turning_cases();
    return_cases();
    stopped_return_cases();
    for(variant=0U;variant<4U;variant++) {
        const float error=variant==0U?1.5f:variant==2U?100.0f:2.5f;
        motion_fixture();
        s_trajectory.section_count=s_trajectory.span_count=1U;
        s_trajectory.duration_ms=1000U;
        s_trajectory.sections[0]=(Zone2MotionSection){1000U,0U,1U,1U,yaw,0U};
        s_trajectory.spans[0]=(Zone2MotionSpan){1000U,SPAN_LINE,0U,
            {.line={{1200.0f,1200.0f},{1340.0f,1200.0f},0.0f,175.0f,0.0f,0.20f,0.20f,yaw}}};
        plan.input.config=s_config;
        plan.input.config.body_length_mm=VEHICLE_BODY_LENGTH_MM;
        plan.input.config.body_width_mm=VEHICLE_BODY_WIDTH_MM;
        plan.input.config.start_heading_deg=90.0f;
        plan.input.box_count=variant==3U?1U:0U;
        plan.input.boxes[0]=(FusionBox){1000.0f,1062.0f,1400.0f,1090.0f};
        CHECK(118U,Zone2MotionReference_PrepareDeparture(&plan,&s_trajectory,center,
            90.0f+error,90.0f+error)==(variant<3U));
        CHECK(119U,s_trajectory.section_count==(variant==1U?2U:variant==2U?3U:1U));
        if(variant==1U) {
            CHECK(120U,Zone2MotionReference_CanRollFromTurn(&s_trajectory,0U,center,92.5f,92.5f,0.0f));
        } else if(variant==2U) {
            CHECK(121U,fabsf(s_trajectory.spans[0].data.turn.delta_rad/yaw)<1.0f &&
                fabsf(s_trajectory.spans[1].data.turn.delta_rad/yaw)<1.0f);
        }
    }
}
