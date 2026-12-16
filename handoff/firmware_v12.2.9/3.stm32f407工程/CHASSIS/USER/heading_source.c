#include "heading_source.h"
#include "app_config.h"
#include "stm32f4xx.h"
#include "chassis_odometry.h"
#include "FreeRTOS.h"
#include "task.h"
#include "hwt101.h"

#if APP_HEADING_SESSION_TEST || (APP_HWT_STATIC_TEST && !APP_HWT_TURN_TEST)
#if configTICK_RATE_HZ != 1000U
#error Heading_source_requires_1000Hz_tick
#endif
#define HEADING_SOURCE_FRESH_MS ODOM_YAW_MAX_AGE_MS

static AppHeadingSource s_heading_source = {0};
static uint32_t s_heading_source_ready = 0U;
volatile uint32_t g_heading_source_valid = 0U;
volatile uint32_t g_heading_source_sequence = 0U;
volatile uint32_t g_heading_source_age_ms = 0U;
volatile uint32_t g_heading_source_angle_age_ms = 0U;
volatile uint32_t g_heading_source_rate_age_ms = 0U;
volatile float g_heading_source_yaw_deg = 0.0f;
volatile float g_heading_source_rate_dps = 0.0f;

#if APP_ZONE2_MISSION_ENABLE && APP_ZONE2_NAV_MOTION_ENABLE
#include <math.h>
extern volatile uint32_t g_vm_test_request;

/* Stationary at power-on. Estimate only before start, never learn a turn. */
typedef struct {
    uint32_t first, last, rate_ms, angles, rates, errors;
    float low, high, sum_rate, last_yaw, travel;
    float sum_t, sum_y, sum_tt, sum_ty;
} HwtWindow;
static HwtWindow window;

/* Accumulate one uninterrupted stationary interval. Publish only at a
 * complete window boundary. Double sums avoid long idle rounding drift. */
typedef struct {
    uint32_t first, angles, rates;
    double travel, sum_rate, sum_t, sum_y, sum_tt, sum_ty;
} HwtFit;
static HwtFit fit;
static uint32_t origin_ms, started;
static float origin_yaw, published_raw_yaw;
volatile uint32_t g_hwt_bias_ready, g_hwt_bias_reject, g_hwt_bias_samples;
volatile float g_hwt_rate_bias_dps, g_hwt_yaw_drift_dps;

extern volatile uint32_t g_reset_flags;
#define HEADING_BKP_MAGIC 0x48575431U
#define HEADING_BKP_VERSION 1U
static uint32_t s_bias_locked, s_calibration_reused;

static uint32_t heading_float_bits(float value)
{
    union { float f; uint32_t u; } v;
    v.f=value; return v.u;
}
static float heading_bits_float(uint32_t value)
{
    union { float f; uint32_t u; } v;
    v.u=value; return v.f;
}
static uint32_t heading_backup_checksum(uint32_t rate,uint32_t drift)
{
    return HEADING_BKP_MAGIC^rate^drift^0xA5A55A5AU;
}
static void heading_backup_enable(void)
{
    RCC->APB1ENR|=RCC_APB1ENR_PWREN; (void)RCC->APB1ENR;
    PWR->CR|=PWR_CR_DBP; (void)PWR->CR;
}
static void heading_save_calibration(float rate,float drift)
{
    uint32_t r=heading_float_bits(rate),d=heading_float_bits(drift);
    uint32_t checksum=heading_backup_checksum(r,d);
    taskENTER_CRITICAL();
    heading_backup_enable();
    RTC->BKP1R=r; RTC->BKP2R=d; RTC->BKP3R=checksum; RTC->BKP4R=HEADING_BKP_VERSION;
    __DMB();
    RTC->BKP0R=HEADING_BKP_MAGIC;
    __DSB();
    taskEXIT_CRITICAL();
}
static uint32_t heading_load_calibration(float *rate,float *drift)
{
    uint32_t magic,version,r,d,checksum;
    float rb,db;
    heading_backup_enable();
    magic=RTC->BKP0R; version=RTC->BKP4R; r=RTC->BKP1R; d=RTC->BKP2R; checksum=RTC->BKP3R;
    if(magic!=HEADING_BKP_MAGIC || version!=HEADING_BKP_VERSION ||
       checksum!=heading_backup_checksum(r,d)) return 0U;
    rb=heading_bits_float(r); db=heading_bits_float(d);
    if(!(rb>=-180.0f && rb<=180.0f) || !(db>=-180.0f && db<=180.0f)) return 0U;
    *rate=rb; *drift=db; return 1U;
}
void App_HeadingSourceBootInit(void)
{
    float rate=0.0f,drift=0.0f;
    uint32_t cold=((g_reset_flags&(RCC_CSR_PORRSTF|RCC_CSR_BORRSTF))!=0U);
    s_bias_locked=0U; s_calibration_reused=0U;
    if(!cold && heading_load_calibration(&rate,&drift)){
        g_hwt_rate_bias_dps=rate; g_hwt_yaw_drift_dps=drift;
        g_hwt_bias_ready=1U; g_hwt_bias_reject=0U; g_hwt_bias_samples=0U;
        s_bias_locked=1U; s_calibration_reused=1U;
        return;
    }
    g_hwt_bias_ready=0U; g_hwt_bias_reject=0U; g_hwt_bias_samples=0U;
    g_hwt_rate_bias_dps=0.0f; g_hwt_yaw_drift_dps=0.0f;
    heading_backup_enable();
    RTC->BKP0R=0U; __DSB();
}
uint32_t App_HeadingSourceCalibrationReused(void)
{
    return s_calibration_reused;
}

static void reject_window(uint32_t reason)
{
    window.angles=0U;
    /* Movement discards the pending fit, not the last usable calibration.
     * A stale/invalid source still requires fresh acquisition as before. */
    if (reason!=2U && reason!=3U) g_hwt_bias_ready=0U;
    g_hwt_bias_reject=reason;
}

static void collect_bias(const AppHeadingSource *s)
{
    HwtWindow *w=&window;
    float rate=s->rate_dps, t, slope, mean, n;
    if (g_hwt_cal_active || g_hwt_cal_request) { reject_window(1U); return; }
    if (g_vm_test_request || s->valid_mask!=3U ||
        s->sample_ms-s->angle_ms>=HEADING_SOURCE_FRESH_MS ||
        s->sample_ms-s->rate_ms>=HEADING_SOURCE_FRESH_MS) {
        reject_window(1U);
        return;
    }
    if (g_hwt_bias_ready && fabsf(rate-g_hwt_rate_bias_dps)>0.5f) {
        reject_window(2U);
        return;
    }
    if (w->angles && (s->angle_ms-w->last>=HEADING_SOURCE_FRESH_MS ||
        s->rate_ms-w->rate_ms>=HEADING_SOURCE_FRESH_MS ||
        w->errors!=g_hwt_checksum_errors)) reject_window(1U);
    if (!w->angles) {
        *w=(HwtWindow){0};
        fit=(HwtFit){0};
        fit.first=s->angle_ms;
        fit.angles=fit.rates=1U;
        fit.sum_rate=rate;
        w->errors=g_hwt_checksum_errors;
        w->first=w->last=s->angle_ms;
        w->last_yaw=s->yaw_deg;
        w->angles=w->rates=1U;
        w->rate_ms=s->rate_ms;
        w->low=w->high=w->sum_rate=rate;
        return;
    }
    if (s->rate_ms!=w->rate_ms) {
        w->rate_ms=s->rate_ms;
        if (rate<w->low) w->low=rate;
        if (rate>w->high) w->high=rate;
        if (w->high-w->low>0.5f) {reject_window(2U);return;}
        fit.sum_rate+=rate;
        fit.rates++;
        w->sum_rate+=rate;
        w->rates++;
    }
    if (s->angle_ms==w->last) return;
    w->last=s->angle_ms;
    {
        float delta=remainderf(s->yaw_deg-w->last_yaw,360.0f);
        double seconds=(double)(w->last-fit.first)*0.001;
        fit.travel+=delta;
        fit.sum_t+=seconds;
        fit.sum_y+=fit.travel;
        fit.sum_tt+=seconds*seconds;
        fit.sum_ty+=seconds*fit.travel;
        fit.angles++;
        w->travel+=delta;
    }
    w->last_yaw=s->yaw_deg;
    t=(float)(w->last-w->first)*0.001f;
    w->sum_t+=t; w->sum_tt+=t*t;
    w->sum_y+=w->travel; w->sum_ty+=t*w->travel;
    w->angles++;
    if (w->last-w->first<1000U) return;
    n=(float)w->angles;
    slope=(n*w->sum_ty-w->sum_t*w->sum_y)/(n*w->sum_tt-w->sum_t*w->sum_t);
    mean=w->sum_rate/(float)w->rates;
    if (fabsf(slope-mean)>0.5f) {reject_window(3U);return;}
    if (fit.angles!=w->angles) {
        double count=(double)fit.angles;
        slope=(float)((count*fit.sum_ty-fit.sum_t*fit.sum_y)/
                      (count*fit.sum_tt-fit.sum_t*fit.sum_t));
        mean=(float)(fit.sum_rate/(double)fit.rates);
        if (fabsf(slope-mean)>0.5f) {reject_window(3U);return;}
    }
    if (!g_hwt_bias_ready) {
        origin_ms=w->last;
        origin_yaw=w->last_yaw;
    }
    g_hwt_bias_samples=fit.angles;
    g_hwt_rate_bias_dps=mean;
    g_hwt_yaw_drift_dps=slope;

    /* Reuse the boundary in the next local check, count it once in fit. */
    w->first=w->last;
    w->angles=w->rates=1U;
    w->low=w->high=w->sum_rate=rate;
    w->travel=w->sum_t=w->sum_y=w->sum_tt=w->sum_ty=0.0f;
    g_hwt_bias_reject=0U;
    g_hwt_bias_ready=1U;
    if(!s_bias_locked) heading_save_calibration(mean,slope);
}

/* Caller holds the start critical section. Keep the sensor's raw data intact. */
uint32_t App_HeadingStartZero(uint32_t now)
{
    if (!g_hwt_bias_ready || !s_heading_source.healthy ||
        now-s_heading_source.angle_ms>=HEADING_SOURCE_FRESH_MS ||
        now-s_heading_source.rate_ms>=HEADING_SOURCE_FRESH_MS) return 0U;
    origin_yaw=published_raw_yaw;
    origin_ms=s_heading_source.angle_ms;
    s_heading_source.yaw_deg=0.0f;
    started=1U;
    return 1U;
}

static void correct_heading(AppHeadingSource *s)
{
    published_raw_yaw=s->yaw_deg;
    if (!started && !s_bias_locked) collect_bias(s);
    if (!g_hwt_bias_ready) {s->healthy=0U;return;}
    s->rate_dps-=g_hwt_rate_bias_dps;
    if (s->valid_mask & 1U)
        s->yaw_deg=remainderf(s->yaw_deg-origin_yaw-
            g_hwt_yaw_drift_dps*((float)(s->angle_ms-origin_ms)*0.001f),360.0f);
}
#endif

/* Safe for task readers, including callers already in a critical section. */
uint32_t App_HeadingSourceRead(AppHeadingSource *snapshot)
{
    uint32_t ready;
    taskENTER_CRITICAL();
    *snapshot = s_heading_source;
    ready = s_heading_source_ready;
    taskEXIT_CRITICAL();
    return ready;
}

/* 唯一生产者TaskA：紧接HWT101_Update调用，不代表运动许可。 */
void App_HeadingSourcePublish(void)
{
    AppHeadingSource value = {0};
    uint32_t now;
    taskENTER_CRITICAL();
    now = (uint32_t)xTaskGetTickCount();
    value.sample_ms = now;
    /* 用真实接收帧龄期还原时间，不能用本次发布时刻冒充新帧。 */
    value.valid_mask=g_hwt_valid_mask & 3U;
    if(g_hwt_angle_age_ms==0xFFFFFFFFU)value.valid_mask &= ~1U;
    if(g_hwt_rate_age_ms==0xFFFFFFFFU)value.valid_mask &= ~2U;
    value.angle_ms=(value.valid_mask & 1U) ? g_hwt_update_tick-g_hwt_angle_age_ms : 0U;
    value.rate_ms=(value.valid_mask & 2U) ? g_hwt_update_tick-g_hwt_rate_age_ms : 0U;
    value.yaw_deg = g_hwt_yaw_deg;
    value.rate_dps = g_hwt_wz_dps;
    value.healthy = ((g_hwt_version_result == 1U) &&
        (value.valid_mask == 3U) &&
        (g_hwt_angle_age_ms < HEADING_SOURCE_FRESH_MS) &&
        (g_hwt_rate_age_ms < HEADING_SOURCE_FRESH_MS) &&
        ((uint32_t)(now - g_hwt_update_tick) < HEADING_SOURCE_FRESH_MS) &&
        ((uint32_t)(App_HeadingFrameAge(&value,now,1U)) < HEADING_SOURCE_FRESH_MS) &&
        ((uint32_t)(App_HeadingFrameAge(&value,now,2U)) < HEADING_SOURCE_FRESH_MS) &&
        (value.yaw_deg >= -180.0f && value.yaw_deg <= 180.0f) &&
        (value.rate_dps >= -2000.0f && value.rate_dps <= 2000.0f) &&
        (g_hwt_cal_active == 0U) && (g_hwt_cal_request == 0U) &&
        (g_hwt_cal_end_tx_result != 2U) &&
        (g_hwt_version_state == 0U) && (g_hwt_version_request == 0U) &&
        (g_hwt_a7_request == 0U)) ? 1U : 0U;
    /* 序号只在完整发布时递增；读者不修改它，允许uint32回绕。 */
#if APP_ZONE2_MISSION_ENABLE && APP_ZONE2_NAV_MOTION_ENABLE
    correct_heading(&value);
#endif
    value.sequence = s_heading_source.sequence + 1U;
    s_heading_source = value;
    s_heading_source_ready = 1U;
    taskEXIT_CRITICAL();
}

/* 唯一观察者CAN任务：只取快照，禁止从这些Watch变量驱动电机。 */
void App_HeadingSourceObserve(void)
{
    AppHeadingSource value;
    uint32_t now, ready, valid;
    taskENTER_CRITICAL();
    value = s_heading_source;
    ready = s_heading_source_ready;
    now = (uint32_t)xTaskGetTickCount();
    taskEXIT_CRITICAL();
    valid = ((ready == 1U) && (value.healthy == 1U) &&
        ((uint32_t)(now - value.sample_ms) < HEADING_SOURCE_FRESH_MS) &&
        ((uint32_t)(App_HeadingFrameAge(&value,now,1U)) < HEADING_SOURCE_FRESH_MS) &&
        ((uint32_t)(App_HeadingFrameAge(&value,now,2U)) < HEADING_SOURCE_FRESH_MS)) ? 1U : 0U;
    g_heading_source_sequence = value.sequence;
    g_heading_source_age_ms = now - value.sample_ms;
    g_heading_source_angle_age_ms = App_HeadingFrameAge(&value,now,1U);
    g_heading_source_rate_age_ms = App_HeadingFrameAge(&value,now,2U);
    g_heading_source_yaw_deg = value.yaw_deg;
    g_heading_source_rate_dps = value.rate_dps;
    /* 失效仍保留原始观测值供排查，必须同时检查valid。 */
    g_heading_source_valid = valid;
}
#endif
