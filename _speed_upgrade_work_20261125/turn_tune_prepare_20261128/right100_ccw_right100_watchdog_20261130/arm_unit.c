#include "watchdog.c"

volatile uint32_t checks,failures,first_failure;
#define CHECK(x) do { ++checks; if (!(x)) { ++failures; if (!first_failure) first_failure=__LINE__; } } while (0)

static void reboot(uint32_t reset_flags)
{
    WatchdogResetEvidence clear={0};
    g_watchdog_reset_evidence=clear;
    g_watchdog_started=0U;
    g_reset_flags=reset_flags;
    g_reset_iwdg=(reset_flags&RCC_CSR_WDGRSTF)!=0U;
    diagnostic_init();
}

void test_entry(void)
{
    WatchdogDiagnosticSample sample={0};
    reboot(RCC_CSR_PORRSTF);
    CHECK(g_watchdog_reset_evidence.before_reset.magic==0U);
    CHECK(RCC->AHB1ENR&RCC_AHB1ENR_BKPSRAMEN);
    CHECK(PWR->CR&PWR_CR_DBP);
    Watchdog_Record(&sample);
    CHECK(s_diagnostic_sequence==0U);

    g_watchdog_started=1U;
    sample.tick=100U;
    sample.link_stage=2U;
    sample.checkpoint=1U;
    Watchdog_Record(&sample);
    sample.tick=120U;
    sample.safety_fault=4U;
    sample.bad_heartbeat=4U;
    sample.checkpoint=2U;
    Watchdog_Record(&sample);
    reboot(RCC_CSR_WDGRSTF|RCC_CSR_PADRSTF);
    CHECK(g_watchdog_reset_evidence.before_reset.sequence==2U);
    CHECK(g_watchdog_reset_evidence.before_reset.sample.tick==120U);
    CHECK(g_watchdog_reset_evidence.first_iwdg.sample.safety_fault==4U);
    CHECK(g_watchdog_reset_evidence.first_iwdg.sample.link_stage==2U);

    g_watchdog_started=1U;
    sample.tick=200U;
    sample.safety_fault=0U;
    Watchdog_Record(&sample);
    sample.tick=220U;
    Watchdog_Record(&sample);
    s_diagnostic->rolling[0].sample.tick=0U; /* Invalid checksum in latest slot. */
    reboot(RCC_CSR_WDGRSTF);
    CHECK(g_watchdog_reset_evidence.before_reset.sample.tick==200U);
    CHECK(g_watchdog_reset_evidence.first_iwdg.sample.tick==120U);

    g_watchdog_started=1U;
    sample.tick=260U;
    Watchdog_Record(&sample);
    s_diagnostic->rolling[0].sequence=2U; /* Interrupted write before magic. */
    s_diagnostic->rolling[0].sample.tick=280U;
    reboot(RCC_CSR_SFTRSTF);
    CHECK(g_watchdog_reset_evidence.before_reset.sample.tick==260U);
    CHECK(g_watchdog_reset_evidence.first_iwdg.sample.tick==120U);
    reboot(RCC_CSR_BORRSTF);
    CHECK(g_watchdog_reset_evidence.before_reset.magic==0U);
    CHECK(g_watchdog_reset_evidence.first_iwdg.magic==0U);
    CHECK(s_diagnostic->first_iwdg.magic==0U);
}
