#include "watchdog.h"
#include "stm32f4xx.h"
#include "stm32f4xx_iwdg.h"
#include "stm32f4xx_dbgmcu.h"
#include "stm32f4xx_rcc.h"
#include <stddef.h>

/* 不冻结验证配置：CPU调试暂停时看门狗继续计时 */
#define WATCHDOG_DEBUG_FREEZE 1U
#define WATCHDOG_WAIT_LIMIT   1000000U
#define WATCHDOG_RELOAD       999U

volatile uint32_t g_watchdog_started = 0U;
volatile uint32_t g_watchdog_feed_count = 0U;
volatile uint32_t g_reset_iwdg = 0U;
volatile uint32_t g_reset_flags = 0U;

#define WATCHDOG_DIAGNOSTIC_MAGIC 0x52545731U
#define WATCHDOG_CAN_FAULT_MAGIC  0x52544331U
typedef struct {
    WatchdogDiagnosticRecord rolling[2];
    WatchdogDiagnosticRecord first_iwdg;
    WatchdogCanFaultRecord can_fault;
} WatchdogDiagnosticStorage;

static volatile WatchdogDiagnosticStorage *const s_diagnostic =
    (volatile WatchdogDiagnosticStorage *)BKPSRAM_BASE;
volatile WatchdogResetEvidence g_watchdog_reset_evidence;
volatile WatchdogCanFaultRecord g_watchdog_can_fault;
static uint32_t s_diagnostic_sequence;

static uint32_t diagnostic_hash(const void *data,size_t size)
{
    const unsigned char *bytes=(const unsigned char *)data;
    uint32_t hash=2166136261U;
    size_t i;
    for (i=0U;i<size;i++) {
        hash=(hash^bytes[i])*16777619U;
    }
    return hash;
}

static uint32_t diagnostic_checksum(const WatchdogDiagnosticRecord *record)
{
    const size_t begin=offsetof(WatchdogDiagnosticRecord,sequence);
    return diagnostic_hash((const unsigned char *)record+begin,
        offsetof(WatchdogDiagnosticRecord,checksum)-begin);
}

static uint32_t diagnostic_valid(const WatchdogDiagnosticRecord *record)
{
    return record->magic==WATCHDOG_DIAGNOSTIC_MAGIC &&
        record->checksum==diagnostic_checksum(record);
}

static void diagnostic_store(volatile WatchdogDiagnosticRecord *dest,
    const WatchdogDiagnosticRecord *src)
{
    dest->magic=0U;
    __DMB();
    dest->sequence=src->sequence;
    dest->sample=src->sample;
    dest->checksum=src->checksum;
    __DMB();
    dest->magic=WATCHDOG_DIAGNOSTIC_MAGIC;
    __DSB();
}

static void diagnostic_init(void)
{
    WatchdogDiagnosticRecord a,b,first;
    WatchdogCanFaultRecord can_fault;
    RCC->APB1ENR |= RCC_APB1ENR_PWREN;
    (void)RCC->APB1ENR;
    PWR->CR |= PWR_CR_DBP;
    (void)PWR->CR;
    RCC->AHB1ENR |= RCC_AHB1ENR_BKPSRAMEN;
    (void)RCC->AHB1ENR;
    __DSB();
    g_watchdog_reset_evidence.reset_flags=g_reset_flags;
    if (g_reset_flags & (RCC_CSR_PORRSTF|RCC_CSR_BORRSTF)) {
        s_diagnostic->first_iwdg.magic=0U;
        s_diagnostic->can_fault.magic=0U;
    } else {
        can_fault=s_diagnostic->can_fault;
        if (can_fault.magic==WATCHDOG_CAN_FAULT_MAGIC &&
            can_fault.checksum==diagnostic_hash(&can_fault.sample,sizeof(can_fault.sample)))
            g_watchdog_can_fault=can_fault;
        a=s_diagnostic->rolling[0];
        b=s_diagnostic->rolling[1];
        first=s_diagnostic->first_iwdg;
        if (!diagnostic_valid(&a) ||
            (diagnostic_valid(&b) && (int32_t)(b.sequence-a.sequence)>0)) a=b;
        if (diagnostic_valid(&a)) {
            g_watchdog_reset_evidence.before_reset=a;
            if (g_reset_iwdg && !diagnostic_valid(&first)) {
                diagnostic_store(&s_diagnostic->first_iwdg,&a);
                first=a;
            }
        }
        if (diagnostic_valid(&first)) g_watchdog_reset_evidence.first_iwdg=first;
    }
    s_diagnostic->rolling[0].magic=0U;
    s_diagnostic->rolling[1].magic=0U;
    s_diagnostic_sequence=0U;
}

void Watchdog_RecordCanFault(const WatchdogCanFaultSample *sample)
{
    WatchdogCanFaultRecord record;
    if (!g_watchdog_started) return;
    record.magic=WATCHDOG_CAN_FAULT_MAGIC;
    record.sample=*sample;
    record.checksum=diagnostic_hash(&record.sample,sizeof(record.sample));
    s_diagnostic->can_fault.magic=0U;
    __DMB();
    s_diagnostic->can_fault.sample=record.sample;
    s_diagnostic->can_fault.checksum=record.checksum;
    __DMB();
    s_diagnostic->can_fault.magic=record.magic;
    __DSB();
    g_watchdog_can_fault=record;
}

void Watchdog_Record(const WatchdogDiagnosticSample *sample)
{
    WatchdogDiagnosticRecord record;
    if (!g_watchdog_started) return;
    record.sequence=++s_diagnostic_sequence;
    record.sample=*sample;
    record.checksum=diagnostic_checksum(&record);
    diagnostic_store(&s_diagnostic->rolling[record.sequence&1U],&record);
}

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
    diagnostic_init();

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
