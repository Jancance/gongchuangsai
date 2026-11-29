#include "turn_brake.h"
#if !APP_TURN_TUNE_ACTIVE || !APP_TURN90_90_ACTIVE
#error turn tuning configuration required
#endif

volatile unsigned checks, failures, first_failure;
#define CK(x) do { ++checks; if(!(x)) { ++failures; if(!first_failure) first_failure=checks; } } while(0)

static void setup(TurnBrake *s, float direction)
{
    TurnBrake_Init(s,0U,0.0f,direction*90.0f,190.0f,2750U,0U);
    CK(s->profile.valid);
    s->tick=990U;
    s->profile_started=1U;
    s->profile_tick=0U;
}

void test_entry(void)
{
    TurnBrake s;
    unsigned k, action;
    float command, direction;
    for(direction=-1.0f;direction<=1.0f;direction+=2.0f)
    {
        setup(&s,direction);
        action=TurnBrake_Step(&s,1000U,direction*91.642f,direction*23.193f,&command);
#ifdef BASELINE
        CK(action==2U && command==0.0f);
#else
        CK(action==0U && command==0.0f && s.stable_ms==0U);
        for(k=1U;k<=70U;k++)
        {
            action=TurnBrake_Step(&s,1000U+10U*k,direction*91.642f,0.0f,&command);
            CK(action==(k==70U) && command==0.0f);
        }
        setup(&s,direction); s.stable_ms=690U;
        CK(TurnBrake_Step(&s,1000U,direction*110.0f,0.0f,&command)==1U && command==0.0f);
        setup(&s,direction); s.stable_ms=690U;
        CK(TurnBrake_Step(&s,1000U,direction*91.642f,direction*1.1f,&command)==0U && s.stable_ms==0U && command==0.0f);
        setup(&s,direction); s.stable_ms=690U;
        CK(TurnBrake_Step(&s,1000U,direction*89.0f,0.0f,&command)==0U && s.stable_ms==0U && direction*command>0.0f);
        setup(&s,direction); s.stable_ms=690U;
        CK(TurnBrake_Step(&s,1000U,direction*89.5f,0.0f,&command)==1U);
        setup(&s,direction);
        CK(TurnBrake_Step(&s,1000U,direction*-2.01f,0.0f,&command)==2U);
        setup(&s,direction);
        CK(TurnBrake_Step(&s,1000U,direction*91.642f,direction*240.1f,&command)==2U);
        setup(&s,direction);
        CK(TurnBrake_Step(&s,1090U,direction*91.642f,0.0f,&command)==2U);
        setup(&s,direction); s.tick=29990U;
        CK(TurnBrake_Step(&s,30000U,direction*91.642f,0.0f,&command)==2U);
#endif
    }
}
