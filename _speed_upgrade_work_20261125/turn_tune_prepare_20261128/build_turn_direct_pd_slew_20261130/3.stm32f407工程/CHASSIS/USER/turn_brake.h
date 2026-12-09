#ifndef TURN_BRAKE_H
#define TURN_BRAKE_H
#include <stdint.h>
#include <math.h>
#include "heading_controller.h"
#include "app_config.h"
#if APP_TURN90_90_ACTIVE && !APP_TURN_TUNE_ACTIVE
#include "motion_profile.h"
#endif
/* Pure remaining-angle controller. Units: degrees, seconds; no hardware access. */
typedef struct {
    uint32_t tick, start_tick, stable_ms, moved;
    uint16_t tail_kp_milli, tail_kd_milli;
    float start_yaw, angle, direction, speed_limit;
    float feedback_angle, feedback_rate, speed, acceleration;
    float lookahead_s;
#if APP_TURN90_90_ACTIVE && !APP_TURN_TUNE_ACTIVE
    MotionProfile profile;
    uint32_t profile_started,profile_tick;
#endif
} TurnBrake;
static __inline float TurnBrake_Clip(float x,float limit)
{ return x>limit ? limit : (x < -limit ? -limit : x); }
static __inline void TurnBrake_Init(TurnBrake *s,uint32_t now,float yaw,float angle,float speed,uint16_t tail_kp_milli,uint16_t tail_kd_milli)
{
    TurnBrake empty={0}; *s=empty;
    s->tick=s->start_tick=now; s->start_yaw=yaw;
    s->angle=fabsf(angle);s->direction=angle>0.0f?1.0f:-1.0f;
    s->speed_limit=speed;s->lookahead_s=0.7f;
    s->tail_kp_milli=(tail_kp_milli>=2000U && tail_kp_milli<=3000U) ? tail_kp_milli : 2000U;
    s->tail_kd_milli=(tail_kd_milli<=1000U) ? tail_kd_milli : 300U;
#if APP_TURN_TUNE_ACTIVE
    s->speed_limit=fminf(speed,120.0f);
#elif APP_TURN90_90_ACTIVE
    {
        MotionProfileLimits limits={190.0f,700.0f,7000.0f};
        s->speed_limit=190.0f;
        if(s->angle==90.0f)(void)MotionProfile_Prepare(&s->profile,90.0f,&limits);
    }
#endif
}
/* Return0=running,1=stable,2=fault. Caller retains freshness/epoch/backend guards. */
static __inline uint32_t TurnBrake_Step(TurnBrake *s,uint32_t now,float yaw,float rate,float *command)
{
    uint32_t elapsed=now-s->tick;
    float observed,rpm;
#if !APP_TURN90_90_ACTIVE
    float dt,remaining,ahead,distance,envelope,want,desired,alpha;
#endif
    *command=0;
    if(!(yaw>=-3600.0f && yaw<=3600.0f && rate>=-(float)(APP_TURN_BRAKE_TRIAL_DPS==190U?240U:200U) && rate<=(float)(APP_TURN_BRAKE_TRIAL_DPS==190U?240U:200U)) ||
       elapsed>=100U || now-s->start_tick>=30000U ||
       !(s->lookahead_s>=0.7f && s->lookahead_s<=0.9f)) return 2U;
    if(!elapsed) return 0U;
    s->tick=now;
#if !APP_TURN90_90_ACTIVE
    dt=(float)elapsed/1000.0f;
#endif
    observed=s->direction*HeadingController_ErrorDeg(yaw,s->start_yaw);
    /* Tuning records the actual stop angle after forward overshoot. */
    if(observed< -2.0f || (!APP_TURN_TUNE_ACTIVE && observed>s->angle+1.0f)) return 2U;
#if APP_TURN_TUNE_ACTIVE
    {
        const float remaining=s->angle-observed;
        const float velocity=s->direction*rate;
        const float kp=(float)s->tail_kp_milli/1000.0f;
        const float kd=(float)s->tail_kd_milli/1000.0f;
        const float goal=(remaining>0.5f) ?
            fmaxf(0.0f,fminf(s->speed_limit,kp*remaining-kd*velocity)) : 0.0f;
        const float max_change=0.5f*(float)elapsed;
        /* Smooth normal deceleration without delaying the final zero request. */
        const float next=(remaining>10.0f) ? fmaxf(goal,s->speed-max_change) : goal;
        s->speed=fminf(next,s->speed+max_change);
        if (remaining<=0.8f && fabsf(rate)<=1.0f) s->stable_ms+=elapsed;
        else s->stable_ms=0U;
        if(s->stable_ms>=700U) return 1U;
        rpm=floorf(s->speed/(6.0f*77.0f/418.0f)*10.0f+0.000001f)*0.1f;
        if(rpm>0.0f) s->moved=1U;
        *command=s->direction*rpm;
        return 0U;
    }
#elif APP_TURN90_90_ACTIVE
    {
        MotionProfileSample ref;
        float elapsed_s,velocity,goal,available,cap;
        if(!s->profile_started){s->profile_started=1U;s->profile_tick=now;}
        elapsed_s=(float)(now-s->profile_tick)/1000.0f;
        if(!MotionProfile_Sample(&s->profile,elapsed_s,&ref))return 2U;
        velocity=s->direction*rate;
        goal=ref.speed_mm_s+4.0f*(ref.position_mm-observed-0.08f*velocity)+
            0.3f*(ref.speed_mm_s-velocity);
        if(elapsed_s>=s->profile.duration_s)
            goal=fminf(15.0f,((float)s->tail_kp_milli/1000.0f)*(s->angle-observed)-((float)s->tail_kd_milli/1000.0f)*velocity);
        goal=fmaxf(0.0f,fminf(190.0f,goal));
        available=fmaxf(0.0f,s->angle-observed-0.28f*fmaxf(0.0f,velocity));
        cap=sqrtf(2000.0f*available);
        goal=fminf(goal,cap);
        if(elapsed_s>=s->profile.duration_s && fabsf(rate)<=1.0f &&
           (fabsf(s->angle-observed)<=0.8f || (APP_TURN_TUNE_ACTIVE && observed>s->angle)))
            s->stable_ms+=elapsed;
        else s->stable_ms=0U;
        if(s->stable_ms>=700U)return 1U;
        rpm=floorf(goal/(6.0f*77.0f/418.0f)*10.0f+0.000001f)*0.1f;
        if(rpm>((float)APP_TURN_BRAKE_MAX_RPM-0.6f))rpm=(float)APP_TURN_BRAKE_MAX_RPM-0.6f;
        if(rpm>0.0f)s->moved=1U;
        *command=s->direction*rpm;
        return 0U;
    }
#else
    alpha=dt/(0.08f+dt);
    s->feedback_angle+=(observed-s->feedback_angle)*alpha;
    s->feedback_rate+=(s->direction*rate-s->feedback_rate)*alpha;
    remaining=s->angle-s->feedback_angle;
    ahead=remaining-s->lookahead_s*(s->feedback_rate>0.0f?s->feedback_rate:0.0f);
    distance=ahead>0.25f?ahead-0.25f:0.0f;
    envelope=sqrtf(144.0f+30.0f*distance)-12.0f;
    want=envelope;
    if(want>2.0f*distance)want=2.0f*distance;
    if(want>s->speed_limit)want=s->speed_limit;
    desired=TurnBrake_Clip((want-s->speed)*5.0f,15.0f);
    s->acceleration+=TurnBrake_Clip(desired-s->acceleration,60.0f*dt);
    s->speed+=s->acceleration*dt;
    if(s->speed<0.0f){s->speed=0.0f;s->acceleration=0.0f;}
    if(s->speed>s->speed_limit){s->speed=s->speed_limit;s->acceleration=0.0f;}
    if(fabsf(remaining)<=(s->stable_ms?0.9f:0.8f) &&
       fabsf(s->feedback_rate)<=0.6f && fabsf(rate)<=1.0f &&
       fabsf(s->angle-observed)<=1.0f) s->stable_ms+=elapsed;
    else s->stable_ms=0U;
    if(s->stable_ms>=700U)return 1U;
    rpm=s->speed/(6.0f*77.0f/418.0f);
    *command=floorf(rpm*10.0f+0.5f)*0.1f;
    if(*command>(int32_t)APP_TURN_BRAKE_MAX_RPM)*command=(int32_t)APP_TURN_BRAKE_MAX_RPM;
    if(*command) s->moved=1U;
    *command=s->direction*(*command);
    return 0U;
#endif
}
#endif
