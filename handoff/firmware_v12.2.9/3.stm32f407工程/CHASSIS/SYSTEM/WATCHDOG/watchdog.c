#include "app_config.h"
#include "watchdog.h"
#include <stddef.h>
#include "stm32f4xx.h"
#include "stm32f4xx_iwdg.h"
#include "stm32f4xx_dbgmcu.h"
#include "stm32f4xx_rcc.h"

/* 不冻结验证配置：CPU调试暂停时看门狗继续计时 */
#define WATCHDOG_DEBUG_FREEZE 1U
#define WATCHDOG_WAIT_LIMIT   1000000U
#define WATCHDOG_RELOAD       999U

volatile uint32_t g_watchdog_started = 0U;
volatile uint32_t g_watchdog_feed_count = 0U;
volatile uint32_t g_reset_iwdg = 0U;
volatile uint32_t g_reset_flags = 0U;

#if APP_ZONE2_MISSION_ENABLE && !APP_ZONE2_CHASSIS_ONLY && !APP_MOTOR_OFFLINE_ONLY
/* Distinct format from the earlier chassis watchdog experiment. */
#define WATCHDOG_STATION_MAGIC 0x53545732U
#define WATCHDOG_NAV_HEALTH_MAGIC 0x4E484C31U
#define WATCHDOG_WHEEL_VERIFY_MAGIC 0x57564C31U
typedef struct {
    WatchdogStationRecord rolling[2];
    WatchdogStationRecord first_fault;
    struct {
        uint32_t magic, checksum;
        uint32_t values[WATCHDOG_NAV_HEALTH_WORDS];
    } nav_health;
    struct {
        uint32_t magic, checksum;
        WatchdogWheelVerify sample;
    } wheel_verify;
} WatchdogStationStorage;

static volatile WatchdogStationStorage *const s_station_log =
    (volatile WatchdogStationStorage *)BKPSRAM_BASE;
static uint32_t s_station_sequence;
volatile WatchdogStationResetEvidence g_watchdog_station_reset;
volatile uint32_t g_watchdog_nav_health_before_reset[WATCHDOG_NAV_HEALTH_WORDS];
volatile WatchdogWheelVerify g_watchdog_wheel_verify_before_reset;

static uint32_t watchdog_checksum(const volatile uint8_t *bytes,size_t size)
{
    uint32_t hash=2166136261U;
    size_t i;
    for(i=0U;i<size;i++)hash=(hash^bytes[i])*16777619U;
    return hash;
}

static uint32_t station_checksum(const volatile WatchdogStationRecord *record)
{
    const volatile uint8_t *bytes=(const volatile uint8_t *)record;
    return watchdog_checksum(bytes+offsetof(WatchdogStationRecord,sequence),
        offsetof(WatchdogStationRecord,checksum)-offsetof(WatchdogStationRecord,sequence));
}

static uint32_t station_valid(const volatile WatchdogStationRecord *record)
{
    return record->magic==WATCHDOG_STATION_MAGIC && record->checksum==station_checksum(record);
}

static void station_store(volatile WatchdogStationRecord *dest,const WatchdogStationRecord *src)
{
    dest->magic=0U;
    __DMB();
    dest->sequence=src->sequence;
    dest->sample=src->sample;
    dest->checksum=src->checksum;
    __DMB();
    dest->magic=WATCHDOG_STATION_MAGIC;
    __DSB();
}

void Watchdog_RecordNavHealth(const volatile uint32_t values[WATCHDOG_NAV_HEALTH_WORDS])
{
    uint32_t i;
    if(g_watchdog_started!=1U || s_station_log->nav_health.magic==WATCHDOG_NAV_HEALTH_MAGIC)return;
    s_station_log->nav_health.magic=0U;
    __DMB();
    for(i=0U;i<WATCHDOG_NAV_HEALTH_WORDS;i++)s_station_log->nav_health.values[i]=values[i];
    s_station_log->nav_health.checksum=watchdog_checksum(
        (const volatile uint8_t *)s_station_log->nav_health.values,sizeof(s_station_log->nav_health.values));
    __DMB();
    s_station_log->nav_health.magic=WATCHDOG_NAV_HEALTH_MAGIC;
    __DSB();
}

void Watchdog_RecordWheelVerify(const WatchdogWheelVerify *sample)
{
    if(g_watchdog_started!=1U || s_station_log->wheel_verify.magic==WATCHDOG_WHEEL_VERIFY_MAGIC)return;
    s_station_log->wheel_verify.sample=*sample;
    s_station_log->wheel_verify.checksum=watchdog_checksum(
        (const volatile uint8_t *)&s_station_log->wheel_verify.sample,sizeof(*sample));
    __DMB();
    s_station_log->wheel_verify.magic=WATCHDOG_WHEEL_VERIFY_MAGIC;
    __DSB();
}

static void station_log_init(void)
{
    RCC->APB1ENR|=RCC_APB1ENR_PWREN;
    (void)RCC->APB1ENR;
    PWR->CR|=PWR_CR_DBP;
    (void)PWR->CR;
    RCC->AHB1ENR|=RCC_AHB1ENR_BKPSRAMEN;
    (void)RCC->AHB1ENR;
    __DSB();
    g_watchdog_station_reset.reset_flags=g_reset_flags;
    if(g_reset_iwdg && !(g_reset_flags&(RCC_CSR_PORRSTF|RCC_CSR_BORRSTF))) {
        const volatile WatchdogStationRecord *a=&s_station_log->rolling[0];
        const volatile WatchdogStationRecord *b=&s_station_log->rolling[1];
        if(!station_valid(a) ||
           (station_valid(b) && (int32_t)(b->sequence-a->sequence)>0))a=b;
        if(station_valid(a))g_watchdog_station_reset.before_reset=*a;
        if(station_valid(&s_station_log->first_fault))
            g_watchdog_station_reset.first_fault=s_station_log->first_fault;
        if(s_station_log->nav_health.magic==WATCHDOG_NAV_HEALTH_MAGIC &&
           s_station_log->nav_health.checksum==watchdog_checksum(
               (const volatile uint8_t *)s_station_log->nav_health.values,sizeof(s_station_log->nav_health.values))) {
            uint32_t i;
            for(i=0U;i<WATCHDOG_NAV_HEALTH_WORDS;i++)
                g_watchdog_nav_health_before_reset[i]=s_station_log->nav_health.values[i];
        }
        if(s_station_log->wheel_verify.magic==WATCHDOG_WHEEL_VERIFY_MAGIC &&
           s_station_log->wheel_verify.checksum==watchdog_checksum(
               (const volatile uint8_t *)&s_station_log->wheel_verify.sample,sizeof(WatchdogWheelVerify)))
            g_watchdog_wheel_verify_before_reset=s_station_log->wheel_verify.sample;
    }
    s_station_log->wheel_verify.magic=0U;
    s_station_log->nav_health.magic=0U;
    s_station_log->rolling[0].magic=0U;
    s_station_log->rolling[1].magic=0U;
    s_station_log->first_fault.magic=0U;
    s_station_sequence=0U;
}

void Watchdog_RecordStation(const WatchdogStationSample *sample)
{
    WatchdogStationRecord record;
    if(g_watchdog_started!=1U)return;
    record.sequence=++s_station_sequence;
    record.sample=*sample;
    record.checksum=station_checksum(&record);
    if((sample->safety_fault || sample->rtos_fault || sample->first_nav_fault ||
        sample->region[3] || sample->region[5] || sample->region[6]) &&
       s_station_log->first_fault.magic!=WATCHDOG_STATION_MAGIC)
        station_store(&s_station_log->first_fault,&record);
    station_store(&s_station_log->rolling[record.sequence&1U],&record);
}
#endif

/* 调度前调用：1成功，2低速时钟未就绪，3寄存器更新超时 */
uint32_t Watchdog_Init(void)
{
    uint32_t wait_count = 0U;

    g_watchdog_started = 0U;
    g_watchdog_feed_count = 0U;
    /* 先保存上次复位原因，再清硬件标志，避免下次误认旧事件 */
    g_reset_flags = RCC->CSR & 0xFE000000U;
    g_reset_iwdg =
        (RCC_GetFlagStatus(RCC_FLAG_IWDGRST) != RESET) ? 1U : 0U;
    RCC_ClearFlag();
#if APP_ZONE2_MISSION_ENABLE && !APP_ZONE2_CHASSIS_ONLY && !APP_MOTOR_OFFLINE_ONLY
    station_log_init();
#endif

    if (WATCHDOG_DEBUG_FREEZE == 1U)
    {
        DBGMCU_APB1PeriphConfig(DBGMCU_IWDG_STOP, ENABLE);
    }
    else
    {
        DBGMCU_APB1PeriphConfig(DBGMCU_IWDG_STOP, DISABLE);
    }

    RCC_LSICmd(ENABLE);
    while (RCC_GetFlagStatus(RCC_FLAG_LSIRDY) == RESET)
    {
        wait_count++;
        if (wait_count >= WATCHDOG_WAIT_LIMIT)
        {
            return 2U;
        }
    }

    IWDG_WriteAccessCmd(IWDG_WriteAccess_Enable);
    IWDG_SetPrescaler(IWDG_Prescaler_64);
    IWDG_SetReload(WATCHDOG_RELOAD);
    IWDG_Enable();
    wait_count = 0U;
    while ((IWDG_GetFlagStatus(IWDG_FLAG_PVU) != RESET) ||
           (IWDG_GetFlagStatus(IWDG_FLAG_RVU) != RESET))
    {
        wait_count++;
        if (wait_count >= WATCHDOG_WAIT_LIMIT)
        {
            return 3U;
        }
    }
    IWDG_ReloadCounter();
    IWDG_WriteAccessCmd(IWDG_WriteAccess_Disable);
    g_watchdog_started = 1U;
    return 1U;
}

/* 正常运行只由监督检查通过后的分支调用 */
void Watchdog_Feed(void)
{
    if (g_watchdog_started != 1U)
    {
        return;
    }
    IWDG_ReloadCounter();
    g_watchdog_feed_count++;
}
