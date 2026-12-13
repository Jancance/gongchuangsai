#include "zone2_motion_reference.h"
#include "vehicle_tuning.h"
#include "station_turn_white.h"
#include <math.h>
#include <string.h>

#define DEG_TO_RAD 0.01745329251994329577f
#define REF_BATCH_MS FUSION_MOTION_FEEDBACK_PERIOD_MS
#define REF_BATCH_S 0.08f
#define REF_SPEED 1700.0f
#define VEHICLE_STRAIGHT_LONGITUDINAL_MM_S 1600.0f
#define VEHICLE_STRAIGHT_LATERAL_MM_S 1400.0f
#define REF_ACCEL 2500.0f
#define REF_JERK 12000.0f
#define LONG_LINE_SPEED 1700.0f
#define LONG_LINE_MIN_MM 780.0f
#define TRACK_MM 2.0f
#define EDGE_TRACK_MM 1.0f
#define EDGE_LENGTH_MM 5.0f
#define CORNER_MIN_EXIT_MM (12.0f*(REF_BATCH_S+36.0f*REF_BATCH_S/2.0f)+TRACK_MM)

typedef struct { float trim,speed; uint32_t duration_ms; } Corner;

static FusionPoint add_scaled(FusionPoint p,FusionPoint d,float s)
{
    return (FusionPoint){p.x_mm+d.x_mm*s,p.y_mm+d.y_mm*s};
}

static FusionPoint delta(FusionPoint from,FusionPoint to)
{
    return (FusionPoint){to.x_mm-from.x_mm,to.y_mm-from.y_mm};
}

static float norm(FusionPoint p)
{
    return sqrtf(p.x_mm*p.x_mm+p.y_mm*p.y_mm);
}

static FusionPoint direction(const FusionPlan *p,uint32_t edge)
{
    FusionPoint d=delta(p->input.points[edge],p->input.points[edge+1U]);
    return add_scaled((FusionPoint){0,0},d,1.0f/p->lengths[edge]);
}

/* Allow small endpoint offsets while keeping genuine diagonal profiles separate. */
static int32_t straight_axis(float forward,float lateral)
{
    const float minor_ratio=.08748866f; /* tan(5 degrees) */
    if(forward!=0.0f && fabsf(lateral)<=minor_ratio*fabsf(forward))
        return forward>0.0f?1:-1;
    if(lateral!=0.0f && fabsf(forward)<=minor_ratio*fabsf(lateral))
        return lateral>0.0f?2:-2;
    return 0;
}

static float edge_speed_cap(FusionPoint unit,float hold_deg,uint32_t tuned_line)
{
    float angle=hold_deg*DEG_TO_RAD;
    float forward=fabsf(unit.x_mm*cosf(angle)+unit.y_mm*sinf(angle));
    float lateral=fabsf(-unit.x_mm*sinf(angle)+unit.y_mm*cosf(angle));
    const uint32_t lateral_axis=forward<.0001f || (tuned_line && straight_axis(forward,lateral)==2);
    float cap=1697.0563f;
    if(forward>1.0e-6f) cap=fminf(cap,VEHICLE_STRAIGHT_LONGITUDINAL_MM_S/forward);
    if(lateral>1.0e-6f)
        cap=fminf(cap,(lateral_axis?VEHICLE_STRAIGHT_LATERAL_MM_S:1200.0f)/lateral);
    return cap;
}

static float corner_duration(const FusionPoint control[6],float hold_deg,
    const ChassisGeometry *geometry,float yaw_delta,float cap)
{
    FusionPoint first[5],second[4],third[3];
    float angle=hold_deg*DEG_TO_RAD,c=cosf(angle),s=sinf(angle);
    float long_bound=0.0f,lateral_bound=0.0f,norm_bound=0.0f;
    float accel_bound=0.0f,jerk_bound=0.0f,wheel_accel=0.0f,wheel_jerk=0.0f;
    float wheel_rpm_per_mm_s=60.0f/(3.14159265358979323846f*geometry->wheel_diameter_mm);
    float duration=0.0f;
    uint32_t i;
    for(i=0U;i<5U;i++) first[i]=add_scaled((FusionPoint){0,0},delta(control[i],control[i+1U]),5.0f);
    for(i=0U;i<4U;i++) second[i]=add_scaled((FusionPoint){0,0},delta(first[i],first[i+1U]),4.0f);
    for(i=0U;i<3U;i++) third[i]=add_scaled((FusionPoint){0,0},delta(second[i],second[i+1U]),3.0f);
    for(i=0U;i<5U;i++) {
        float x=first[i].x_mm*c+first[i].y_mm*s;
        float y=-first[i].x_mm*s+first[i].y_mm*c;
        long_bound=fmaxf(long_bound,fabsf(x));lateral_bound=fmaxf(lateral_bound,fabsf(y));
        norm_bound=fmaxf(norm_bound,norm(first[i]));
    }
    for(i=0U;i<4U;i++) {
        float x=second[i].x_mm*c+second[i].y_mm*s;
        float y=-second[i].x_mm*s+second[i].y_mm*c;
        accel_bound=fmaxf(accel_bound,norm(second[i]));
        wheel_accel=fmaxf(wheel_accel,(fabsf(x)+fabsf(y))*wheel_rpm_per_mm_s);
    }
    for(i=0U;i<3U;i++) {
        float x=third[i].x_mm*c+third[i].y_mm*s;
        float y=-third[i].x_mm*s+third[i].y_mm*c;
        jerk_bound=fmaxf(jerk_bound,norm(third[i]));
        wheel_jerk=fmaxf(wheel_jerk,(fabsf(x)+fabsf(y))*wheel_rpm_per_mm_s);
    }
    if(yaw_delta!=0.0f) {
        const FusionMotionLimits *limits=&g_fusion_motion_limits;
        const float arm=.5f*(geometry->track_width_mm+geometry->wheelbase_mm);
        const float phi=fabsf(yaw_delta),v=1.875f*phi,a=5.773503f*phi,j=60.0f*phi;
        const float body_a=accel_bound+v*norm_bound;
        const float body_j=jerk_bound+2.0f*v*accel_bound+(a+v*v)*norm_bound;
        const float q=1.414214f*wheel_rpm_per_mm_s;
        duration=fmaxf(norm_bound/fminf(cap,1200.0f),v/limits->yaw_v);
        duration=fmaxf(duration,sqrtf(a/limits->yaw_a));
        duration=fmaxf(duration,powf(j/limits->yaw_j,1.0f/3.0f));
        duration=fmaxf(duration,sqrtf(accel_bound/REF_ACCEL));
        duration=fmaxf(duration,powf(jerk_bound/REF_JERK,1.0f/3.0f));
        duration=fmaxf(duration,(q*norm_bound+wheel_rpm_per_mm_s*arm*v)/620.0f);
        duration=fmaxf(duration,sqrtf((q*body_a+wheel_rpm_per_mm_s*arm*a)/limits->wheel_a));
        return fmaxf(duration,powf((q*body_j+wheel_rpm_per_mm_s*arm*j)/limits->wheel_j,1.0f/3.0f));
    }
    duration=fmaxf(long_bound/1600.0f,lateral_bound/1200.0f);
    duration=fmaxf(duration,norm_bound/1697.0563f);
    duration=fmaxf(duration,sqrtf(accel_bound/REF_ACCEL));
    duration=fmaxf(duration,powf(jerk_bound/REF_JERK,1.0f/3.0f));
    duration=fmaxf(duration,wheel_rpm_per_mm_s*(long_bound+lateral_bound)/620.0f);
    duration=fmaxf(duration,sqrtf(wheel_accel/1000.0f));
    duration=fmaxf(duration,powf(wheel_jerk/4500.0f,1.0f/3.0f));
    return duration;
}
static float wraps_deg(float heading)
{
    float a=fmodf(heading+180.0f,360.0f);
    return a+(a<0.0f?180.0f:-180.0f);
}

static float support(float lo,float hi,float a,float b)
{
    float peak=fmaxf(a*fabsf(cosf(lo))+b*fabsf(sinf(lo)),
                     a*fabsf(cosf(hi))+b*fabsf(sinf(hi)));
    float angle=atan2f(b,a);
    int32_t k;
    for(k=-2;k<=2;k++) {
        float peak_angle=(float)k*180.0f*DEG_TO_RAD;
        if((lo<=peak_angle+angle && hi>=peak_angle+angle) ||
           (lo<=peak_angle-angle && hi>=peak_angle-angle))
            return sqrtf(a*a+b*b);
    }
    return peak;
}

static FusionPoint body_extent(const FusionConfig *c,float heading)
{
    float l=c->body_length_mm*.5f,w=c->body_width_mm*.5f;
    float lo=(heading-c->heading_budget_deg)*DEG_TO_RAD;
    float hi=(heading+c->heading_budget_deg)*DEG_TO_RAD;
    return (FusionPoint){support(lo,hi,l,w)+c->position_budget_mm,
                         support(lo,hi,w,l)+c->position_budget_mm};
}

static uint32_t box_overlap(FusionBox a,FusionBox b)
{
    return a.min_x<=b.max_x && b.min_x<=a.max_x &&
           a.min_y<=b.max_y && b.min_y<=a.max_y;
}

static const FusionBox yellow[4]={{550,550,1000,1000},{550,1400,1000,1850},
    {1400,550,1850,1000},{1400,1400,1850,1850}};

static FusionBox point_bounds(const FusionPoint *p,uint32_t count)
{
    FusionBox hull={p[0].x_mm,p[0].y_mm,p[0].x_mm,p[0].y_mm};
    uint32_t i;
    for(i=1U;i<count;i++) {
        hull.min_x=fminf(hull.min_x,p[i].x_mm);
        hull.min_y=fminf(hull.min_y,p[i].y_mm);
        hull.max_x=fmaxf(hull.max_x,p[i].x_mm);
        hull.max_y=fmaxf(hull.max_y,p[i].y_mm);
    }
    return hull;
}

static uint32_t clear_hull(const FusionInput *in,FusionBox hull,
    FusionPoint extent,float tracking,uint32_t astar,uint32_t white)
{
    uint32_t i;
    const FusionBox center={hull.min_x-tracking,hull.min_y-tracking,
        hull.max_x+tracking,hull.max_y+tracking};
    hull.min_x-=extent.x_mm+tracking;
    hull.min_y-=extent.y_mm+tracking;
    hull.max_x+=extent.x_mm+tracking;
    hull.max_y+=extent.y_mm+tracking;
    if(hull.min_x<=0.0f || hull.min_y<=0.0f ||
       hull.max_x>=FIELD_SIZE_MM || hull.max_y>=FIELD_SIZE_MM) return 0U;
    for(i=0U;i<4U;i++) if(box_overlap(hull,yellow[i])) return 0U;
    /* A* forbids the occupied cells. Keep the reference center in its free
     * corridor; the full grid square is not the obstacle's measured outline. */
    for(i=0U;i<in->box_count;i++) {
        const FusionBox box=in->boxes[i];
        if(i<ZONE2_RADAR_FIXED_BOX_COUNT &&
            StationTurnWhiteBox(white,box.min_x,box.min_y,box.max_x,box.max_y))continue;
        if(box_overlap(astar && i>=ZONE2_RADAR_FIXED_BOX_COUNT?center:hull,box)) return 0U;
    }
    return 1U;
}

static uint32_t disk_clear_box(FusionBox hull,FusionBox box,float radius)
{
    const float dx=fmaxf(0.0f,fmaxf(box.min_x-hull.max_x,hull.min_x-box.max_x));
    const float dy=fmaxf(0.0f,fmaxf(box.min_y-hull.max_y,hull.min_y-box.max_y));
    return dx*dx+dy*dy>radius*radius;
}

static uint32_t clear_disk_hull(const FusionInput *in,FusionBox hull,
    float radius,float tracking,uint32_t astar)
{
    uint32_t i;
    radius+=tracking;
    if(hull.min_x<=radius || hull.min_y<=radius ||
       hull.max_x>=FIELD_SIZE_MM-radius || hull.max_y>=FIELD_SIZE_MM-radius)return 0U;
    for(i=0U;i<4U;i++) if(!disk_clear_box(hull,yellow[i],radius))return 0U;
    for(i=0U;i<in->box_count;i++)
        if(!disk_clear_box(hull,in->boxes[i],
            astar && i>=ZONE2_RADAR_FIXED_BOX_COUNT?tracking:radius))return 0U;
    return 1U;
}

static uint32_t sweep_hull(const FusionInput *in,const FusionPoint *p,uint32_t count,
    FusionPoint extent,float tracking,uint32_t depth,uint32_t astar,uint32_t disk)
{
    FusionPoint work[6],left[6],right[6];
    const FusionBox hull=point_bounds(p,count);
    uint32_t i,n;
    if(disk?clear_disk_hull(in,hull,extent.x_mm,tracking,astar):
        clear_hull(in,hull,extent,tracking,astar,0U)) return 1U;
    if(!depth) return 0U;
    memcpy(work,p,count*sizeof(*p));
    for(n=count;n>0U;n--) {
        left[count-n]=work[0];
        right[n-1U]=work[n-1U];
        for(i=0U;i+1U<n;i++) work[i]=add_scaled(work[i],delta(work[i],work[i+1U]),.5f);
    }
    return sweep_hull(in,left,count,extent,tracking,depth-1U,astar,disk) &&
           sweep_hull(in,right,count,extent,tracking,depth-1U,astar,disk);
}

static uint32_t sweep(const FusionInput *in,const FusionPoint *p,uint32_t count,
    FusionPoint extent,float tracking,uint32_t depth,uint32_t astar)
{
    return sweep_hull(in,p,count,extent,tracking,depth,astar,0U);
}

static uint32_t clear_line(const FusionPlan *p,uint32_t i,FusionPoint ext,uint32_t astar)
{
    FusionPoint pair[2]={p->input.points[i],p->input.points[i+1U]};
    FusionPoint unit=direction(p,i),a=pair[0],b=pair[1];
    float len=p->lengths[i];
    uint32_t last=i+2U==p->input.count;
    if(i==0U) {
        float near=fminf(EDGE_LENGTH_MM,len);
        pair[1]=add_scaled(a,unit,near);
        if(!sweep(&p->input,pair,2U,ext,EDGE_TRACK_MM,7U,astar)) return 0U;
        a=pair[1];
        if(near==len) return 1U;
    }
    if(last) {
        float near=fminf(EDGE_LENGTH_MM,norm(delta(a,b)));
        pair[0]=add_scaled(b,unit,-near);
        pair[1]=b;
        if(!sweep(&p->input,pair,2U,ext,EDGE_TRACK_MM,7U,astar)) return 0U;
        b=pair[0];
        if(near>=norm(delta(a,pair[1]))) return 1U;
    }
    pair[0]=a;
    pair[1]=b;
    return sweep(&p->input,pair,2U,ext,TRACK_MM,7U,astar);
}

static uint32_t fit_line(float length,float initial,float final,float cap,Zone2MotionSpan *span)
{
    static const uint32_t ramp_counts[]={5U,8U,10U,15U,20U,25U,30U,40U};
    uint32_t best=0U,i,n;
    float lo=fmaxf(initial,final),base=fminf(initial,final);
    for(i=0U;i<sizeof(ramp_counts)/sizeof(ramp_counts[0]);i++) {
        uint32_t ramp=ramp_counts[i];
        float b=(float)ramp*REF_BATCH_S;
        for(n=0U;n<=200U;n++) {
            uint32_t total=n+2U*ramp;
            float cruise=(length-b*(initial+final)*.5f)/((float)n*REF_BATCH_S+b);
            float change=cruise-base;
            if(cruise+0.0001f<lo || (best && total>=best)) break;
            if(cruise<=cap && 1.5f*change<=REF_ACCEL*b && 6.0f*change<=REF_JERK*b*b) {
                best=total;
                span->duration_ms=best*REF_BATCH_MS;
                span->ramp_ms=ramp*REF_BATCH_MS;
                span->kind=SPAN_LINE;
                span->data.line.entry=initial;
                span->data.line.cruise=cruise;
                span->data.line.exit=final;
                break;
            }
        }
    }
    return best!=0U;
}

static FusionPoint turning_extent(const FusionConfig *c)
{
    float radius=.5f*norm((FusionPoint){c->body_length_mm,c->body_width_mm})+c->position_budget_mm;
    return (FusionPoint){radius,radius};
}

typedef struct { float peak,rise_blend,fall_blend; int32_t direction; } StraightProfile;
typedef struct { float acceleration,blend; } RampLimits;

static const StraightProfile *straight_profile(FusionPoint unit,float heading)
{
    static const StraightProfile profiles[]={
        {VEHICLE_STRAIGHT_LONGITUDINAL_MM_S,.24f,.32f,1},
        {VEHICLE_STRAIGHT_LONGITUDINAL_MM_S,.24f,.40f,-1},
        {VEHICLE_STRAIGHT_LATERAL_MM_S,.48f,.40f,2},
        {VEHICLE_STRAIGHT_LATERAL_MM_S,.40f,.32f,-2}
    };
    const float angle=heading*DEG_TO_RAD,c=cosf(angle),s=sinf(angle);
    const float forward=unit.x_mm*c+unit.y_mm*s;
    const float lateral=-unit.x_mm*s+unit.y_mm*c;
    const int32_t axis=straight_axis(forward,lateral);
    uint32_t i;
    for(i=0U;i<sizeof(profiles)/sizeof(profiles[0]);i++)
        if(profiles[i].direction==axis)return &profiles[i];
    return 0;
}

static float s_ramp_time(float change,RampLimits limits)
{
    if(change<=limits.acceleration*limits.blend)
        return 2.0f*sqrtf(change*limits.blend/limits.acceleration);
    return change/limits.acceleration+limits.blend;
}

static float s_ramp_distance(float entry,float exit,float peak,
    RampLimits rising,RampLimits falling,float *rise,float *fall)
{
    *rise=s_ramp_time(peak-entry,rising);
    *fall=s_ramp_time(peak-exit,falling);
    return .5f*((entry+peak)*(*rise)+(exit+peak)*(*fall));
}

/* Exact join speed needs a millisecond duration instead of the ordinary 80 ms grid. */
static uint32_t fit_single_ramp_line(float length,float entry,float exit,Zone2MotionSpan *span)
{
    const float cruise=fmaxf(entry,exit);
    const float minimum=fminf(entry,exit);
    const float change=cruise-minimum;
    const float minimum_ramp=fmaxf(1.5f*change/REF_ACCEL,sqrtf(6.0f*change/REF_JERK));
    float seconds,ramp;
    if(change<=0.0f || length<.5f*(minimum+cruise)*minimum_ramp)
        return 0U;
    span->duration_ms=(uint32_t)ceilf((length+.5f*change*minimum_ramp)*1000.0f/cruise);
    seconds=.001f*(float)span->duration_ms;
    ramp=2.0f*(cruise*seconds-length)/change;
    if(ramp>seconds)return 0U;
    span->kind=SPAN_LINE;span->ramp_ms=0U;
    span->data.line.entry=entry;span->data.line.cruise=cruise;span->data.line.exit=exit;
    span->data.line.rise_s=entry<exit?ramp:0.0f;
    span->data.line.fall_s=entry>exit?ramp:0.0f;
    return 1U;
}

static uint32_t fit_s_line(float length,float entry,float exit,float cap,
    const StraightProfile *profile,Zone2MotionSpan *span)
{
    const float minimum=fmaxf(entry,exit);
    RampLimits rising={REF_ACCEL,REF_ACCEL/REF_JERK},falling=rising;
    float lo=minimum,hi=fminf(cap,LONG_LINE_SPEED),peak,rise,fall,dist,seconds;
    uint32_t i,duration_ms;
    if(profile) {
        /* Retain the measured directional ramps for arbitrary cruise distances. */
        rising=(RampLimits){profile->peak/(profile->rise_blend+.40f),profile->rise_blend};
        falling=(RampLimits){profile->peak/(profile->fall_blend+.40f),profile->fall_blend};
    }
    if(hi<=minimum || s_ramp_distance(entry,exit,lo,rising,falling,&rise,&fall)>length)
        return 0U;

    /* Find the fastest feasible peak and fit its exact millisecond duration. */
    if(s_ramp_distance(entry,exit,hi,rising,falling,&rise,&fall)<=length) lo=hi;
    else for(i=0U;i<24U;i++) {
        peak=.5f*(lo+hi);
        if(s_ramp_distance(entry,exit,peak,rising,falling,&rise,&fall)<=length) lo=peak;
        else hi=peak;
    }
    dist=s_ramp_distance(entry,exit,lo,rising,falling,&rise,&fall);
    if(lo<=0.0f) return 0U;
    seconds=rise+fall+(length-dist)/lo;
    duration_ms=(uint32_t)ceilf(seconds*1000.0f);
    seconds=(float)duration_ms*.001f;
    hi=lo;
    lo=minimum;
    for(i=0U;i<24U;i++) {
        peak=.5f*(lo+hi);
        dist=s_ramp_distance(entry,exit,peak,rising,falling,&rise,&fall);
        if(dist+peak*(seconds-rise-fall)<length) lo=peak;
        else hi=peak;
    }
    peak=.5f*(lo+hi);
    dist=s_ramp_distance(entry,exit,peak,rising,falling,&rise,&fall);
    if(seconds<rise+fall || fabsf(dist+peak*(seconds-rise-fall)-length)>.005f) return 0U;
    span->kind=SPAN_S_LINE;
    span->ramp_ms=0U;
    span->duration_ms=duration_ms;
    span->data.line.entry=entry;
    span->data.line.exit=exit;
    span->data.line.cruise=peak;
    span->data.line.rise_s=rise;
    span->data.line.fall_s=fall;
    span->data.line.rise_blend_s=rising.blend;
    span->data.line.fall_blend_s=falling.blend;
    span->data.line.straight_direction=profile?profile->direction:0;
    return 1U;
}

static void constant_line(uint32_t duration_ms,float speed,Zone2MotionSpan *span)
{
    *span=(Zone2MotionSpan){0};
    span->kind=SPAN_LINE;
    span->duration_ms=duration_ms;
    span->data.line.entry=span->data.line.cruise=span->data.line.exit=speed;
}

static uint32_t corner_controls(const FusionPlan *p,uint32_t node,float trim,
    uint32_t trusted_radar,FusionPoint control[6])
{
    static const float guide_scale[]={.2f,.6f,1.0f};
    const FusionPoint before=p->input.points[node-1U],after=p->input.points[node+1U];
    const FusionPoint c=p->input.points[node],a=direction(p,node-1U),b=direction(p,node);
    const uint32_t clearance_guide=trusted_radar &&
        ((c.x_mm==335.0f && c.y_mm==1200.0f &&
          before.x_mm==300.0f && after.x_mm==300.0f &&
          ((before.y_mm==300.0f && after.y_mm==2100.0f) ||
           (before.y_mm==2100.0f && after.y_mm==300.0f))) ||
         (c.x_mm==1200.0f && c.y_mm==2070.0f &&
          before.y_mm==2100.0f && after.y_mm==2100.0f &&
          ((before.x_mm==300.0f && after.x_mm==2100.0f) ||
           (before.x_mm==2100.0f && after.x_mm==300.0f))));
    uint32_t i;
    /* Equal axial control spacing preserves speed through the white-zone offset. */
    for(i=0U;i<3U;i++) {
        const float inbound=clearance_guide?trim*guide_scale[2U-i]:trim*(float)(3U-i)/3.0f;
        const float outbound=clearance_guide?trim*guide_scale[i]:trim*(float)(i+1U)/3.0f;
        control[i]=add_scaled(c,a,-inbound);
        control[3U+i]=add_scaled(c,b,outbound);
    }
    return clearance_guide;
}

static float blend_progress(float u)
{
    return u*u*u*(10.0f+u*(6.0f*u-15.0f));
}

static FusionPoint sample_blend(const FusionPoint control[6],float u)
{
    const float v=1.0f-u;
    const float basis[6]={v*v*v*v*v,5.0f*u*v*v*v*v,10.0f*u*u*v*v*v,
        10.0f*u*u*u*v*v,5.0f*u*u*u*u*v,u*u*u*u*u};
    FusionPoint p={0};
    uint32_t i;
    for(i=0U;i<6U;i++)p=add_scaled(p,control[i],basis[i]);
    return p;
}

static uint32_t rolling_corner_clear(const FusionInput *in,const FusionPoint control[6],uint32_t astar)
{
    /* The curve stays inside each subdivided control hull. Bound all yaw
     * angles by the turning disk and retain the configured tracking margin. */
    return sweep_hull(in,control,6U,turning_extent(&in->config),TRACK_MM,7U,astar,1U);
}

static void select_corner(const FusionPlan *p,uint32_t node,float before_heading,float after_heading,
    uint32_t trusted_radar,uint32_t checked,uint32_t rolling_turn,
    float trim_limit,uint32_t astar,Corner *out)
{
    FusionPoint a=direction(p,node-1U),b=direction(p,node);
    FusionPoint control[6];
    Zone2MotionSpan scratch;
    float before=p->lengths[node-1U],after=p->lengths[node];
    float turn=atan2f(a.x_mm*b.y_mm-a.y_mm*b.x_mm,a.x_mm*b.x_mm+a.y_mm*b.y_mm);
    float trim=fminf(trim_limit,.4f*before);
    trim=fminf(trim,.4f*after);
    float exit=after-trim-(node+2U<p->input.count?.4f*after:0.0f);
    float cap_a=fminf(edge_speed_cap(a,before_heading,0U),p->input.speed_mm_s[node-1U]);
    float cap_b=fminf(edge_speed_cap(b,after_heading,0U),p->input.speed_mm_s[node]);
    float yaw=wraps_deg(after_heading-before_heading)*DEG_TO_RAD;
    FusionPoint ext=body_extent(&p->input.config,before_heading);
    float cap=fminf(cap_a,cap_b);
    FusionPoint bisector=add_scaled(a,b,1.0f);
    float join,t,projection,projection_min,projection_max;
    uint32_t ticks,i,clearance_guide;
    if(fabsf(turn)<1.0e-6f*DEG_TO_RAD || fabsf(turn)>150.0f*DEG_TO_RAD ||
       trim<8.0f || exit<CORNER_MIN_EXIT_MM || cap<12.0f) return;
    clearance_guide=corner_controls(p,node,trim,trusted_radar,control);
    if(yaw!=0.0f && (checked || rolling_turn)) {
        if(!rolling_corner_clear(&p->input,control,astar))return;
    } else if(checked && !sweep(&p->input,control,6U,ext,TRACK_MM,7U,astar)) return;
    t=corner_duration(control,before_heading,&p->input.config.geometry,
        rolling_turn?0.0f:yaw,cap);
    join=trusted_radar?5.0f*norm(delta(control[0],control[1])):trim;
    projection_min=projection_max=(control[0].x_mm-p->input.points[node].x_mm)*bisector.x_mm+
        (control[0].y_mm-p->input.points[node].y_mm)*bisector.y_mm;
    for(i=1U;i<6U;i++) {
        projection=(control[i].x_mm-p->input.points[node].x_mm)*bisector.x_mm+
            (control[i].y_mm-p->input.points[node].y_mm)*bisector.y_mm;
        projection_min=fminf(projection_min,projection);
        projection_max=fmaxf(projection_max,projection);
    }
    projection=(projection_max-projection_min)/norm(bisector);
    t=fmaxf(t,(yaw!=0.0f?join:1.5f*trim)/cap);
    /* Time the translation through the corner for the existing direct yaw loop. */
    if(rolling_turn)t=fmaxf(t,logf(fabsf(yaw)/(ZONE2_ROLLING_EXIT_ERROR_DEG*DEG_TO_RAD))/
        FUSION_MOTION_TURN_KP);
    else if(yaw!=0.0f)t=fmaxf(t,2.08f);
    ticks=(uint32_t)ceilf(t/REF_BATCH_S);
    for(;;ticks++) {
        float v=join/((float)ticks*REF_BATCH_S);
        if(projection/((float)ticks*REF_BATCH_S)<12.0f) return;
        if((fit_line(before-trim,0.0f,v,cap_a,&scratch) ||
            (clearance_guide && fit_s_line(before-trim,0.0f,v,cap_a,0,&scratch))) &&
           (fit_line(after-trim,v,0.0f,cap_b,&scratch) ||
            (clearance_guide && fit_s_line(after-trim,v,0.0f,cap_b,0,&scratch)))) {
            out->trim=trim;
            out->speed=v;
            out->duration_ms=ticks*REF_BATCH_MS;
            return;
        }
    }
}

static void push_span(Zone2MotionReference *r,const Zone2MotionSpan *span)
{
    Zone2MotionSection *section=&r->sections[r->section_count];
    r->spans[r->span_count++]=*span;
    section->span_count++;
    section->hold_rad=r->hold_rad;
    section->duration_ms+=span->duration_ms;
    r->duration_ms+=span->duration_ms;
}

static void finish_section(Zone2MotionReference *r)
{
    r->section_count++;
    if(r->section_count<ZONE2_MOTION_SECTION_COUNT)
        r->sections[r->section_count].first_span=r->span_count;
}

enum { CHECKED_ROUTE, RADAR_STATIONARY_ROUTE, RADAR_QR_ROUTE,
       RADAR_CHECKED_ROUTE, RADAR_STATION_END_TURNS_ROUTE, RADAR_MOVING_ROUTE };

volatile uint32_t g_zone2_astar_sweep_fallback_run_id;
volatile uint32_t g_zone2_astar_sweep_fallback_path_id;
volatile uint32_t g_zone2_astar_sweep_fallback_mask;

static uint32_t record_sweep_failure(uint32_t *diagnostic,uint32_t mask)
{
    if(!diagnostic)return 0U;
    *diagnostic|=mask;
    return 1U;
}

static uint32_t add_turn(const FusionPlan *p,Zone2MotionReference *r,FusionPoint point,
    float heading,float turn,uint32_t mode,uint32_t *diagnostic,uint32_t white)
{
    Zone2MotionSpan span={0};
    if(fabsf(turn)<.001f) return 1U;
    if(white && !StationTurnWhiteClear(white,point.x_mm,point.y_mm,
         p->input.config.body_length_mm,p->input.config.body_width_mm))return 0U;
    if(fabsf(fabsf(turn)-90.0f)>=.001f ||
       ((mode==CHECKED_ROUTE || mode==RADAR_CHECKED_ROUTE || mode==RADAR_MOVING_ROUTE ||
         mode==RADAR_STATION_END_TURNS_ROUTE) &&
        !clear_hull(&p->input,point_bounds(&point,1U),turning_extent(&p->input.config),TRACK_MM+.5f,
            APP_ZONE2_LOCAL_ASTAR && mode!=CHECKED_ROUTE,white) &&
        !record_sweep_failure(diagnostic,ZONE2_ASTAR_SWEEP_TURN))) return 0U;
    span.kind=SPAN_TURN;
    span.duration_ms=2080U;
    span.data.turn.center=point;
    span.data.turn.start_rad=heading*DEG_TO_RAD;
    span.data.turn.delta_rad=turn*DEG_TO_RAD;
    if(mode==RADAR_STATIONARY_ROUTE || mode==RADAR_CHECKED_ROUTE || mode==RADAR_MOVING_ROUTE ||
       mode==RADAR_STATION_END_TURNS_ROUTE)
        r->sections[r->section_count].rolling_turn_exit=ZONE2_RADAR_STATIONARY_TURN;
    push_span(r,&span);
    finish_section(r);
    return 1U;
}

static float edge_heading(const FusionPlan *p,uint32_t edge,float hold,float goal,
    uint32_t station_end_turns)
{
    if(station_end_turns) return hold;
    if(p->heading_node2) {
        if(edge>=p->heading_node2) return goal;
        if(p->heading_node && edge>=p->heading_node) return p->middle_heading_deg;
    } else if(p->heading_node && edge>=p->heading_node) return goal;
    return hold;
}

static void limit_corner_speed(Corner *corner,float adjacent,float length)
{
    float lo=adjacent,hi=corner->speed;
    uint32_t i;
    if(!corner->duration_ms || hi<=lo || length<=0.0f)return;
    for(i=0U;i<16U;i++) {
        const float speed=i?.5f*(lo+hi):hi;
        const float change=speed-adjacent;
        const float time=fmaxf(1.5f*change/REF_ACCEL,sqrtf(6.0f*change/REF_JERK));
        if(.5f*(adjacent+speed)*time<=length) {
            if(!i)return;
            lo=speed;
        } else hi=speed;
    }
    if(lo>0.0f) {
        const float distance=corner->speed*(float)corner->duration_ms;
        corner->duration_ms=(uint32_t)ceilf(distance/(lo*REF_BATCH_MS))*REF_BATCH_MS;
        corner->speed=distance/(float)corner->duration_ms;
    }
}

/* Zero-speed nodes bound each pass. The QR node has a fixed crossing speed. */
static void plan_corner_speeds(const FusionPlan *p,Corner *corners,uint32_t end)
{
    uint32_t i;
    for(i=end;i>0U;i--)
        limit_corner_speed(&corners[i-1U],corners[i].speed,
            p->lengths[i-1U]-corners[i-1U].trim-corners[i].trim);
    for(i=1U;i<=end;i++)
        limit_corner_speed(&corners[i],corners[i-1U].speed,
            p->lengths[i-1U]-corners[i-1U].trim-corners[i].trim);
}

static uint32_t prepare_with_stop(const FusionPlan *p,Zone2MotionReference *r,
    uint32_t stop_node,uint32_t mode,uint32_t qr_node,uint32_t *diagnostic)
{
    Corner corners[FUSION_POINTS]={0};
    Zone2MotionSpan span={0},scan_span={0};
    const FusionInput *in;
    uint32_t i,n,drop,turn_node,turn_node2,first_moving_turn;
    float start,hold,goal;
    const uint32_t stationary=mode==RADAR_STATIONARY_ROUTE || mode==RADAR_CHECKED_ROUTE;
    const uint32_t astar=APP_ZONE2_LOCAL_ASTAR && mode!=CHECKED_ROUTE;
    const uint32_t station_end_turns=mode==RADAR_STATION_END_TURNS_ROUTE;
    const uint32_t checked=mode==CHECKED_ROUTE || mode==RADAR_CHECKED_ROUTE ||
        mode==RADAR_MOVING_ROUTE || station_end_turns;
    uint32_t line_failures=0U,attempt_failures;
    uint32_t *attempt_diagnostic=diagnostic?&attempt_failures:0;
    const uint32_t scan_node=qr_node?qr_node:(mode==RADAR_QR_ROUTE?stop_node:0U);
    uint32_t lateral_scan=0U,curved_scan=0U,side_to_north=0U;
    if(!r) return 0U;
    r->section_count=0U;
    if(!p || p->valid!=1U || p->input.count<2U || p->input.count>FUSION_POINTS ||
       p->input.box_count>FUSION_BOXES) return 0U;
    in=&p->input;
    n=in->count-1U;
    start=wraps_deg(in->config.start_heading_deg);
    hold=wraps_deg(station_end_turns?
        ((StationTurnWhite(in->identity.path_id,in->points[n].x_mm,in->points[n].y_mm) &&
          fabsf(fabsf(wraps_deg(in->config.goal_heading_deg-start))-90.0f)<.001f)?
            start:start-90.0f):p->hold_heading_deg);
    goal=wraps_deg(in->config.goal_heading_deg);
    turn_node=station_end_turns?0U:p->heading_node;
    turn_node2=station_end_turns?0U:p->heading_node2;
    first_moving_turn=turn_node?turn_node:turn_node2;
    if(turn_node && (mode==CHECKED_ROUTE || turn_node>=n || turn_node==stop_node)) return 0U;
    if(turn_node2 && (mode==CHECKED_ROUTE || turn_node2>=n || turn_node2<=turn_node ||
                      turn_node2==stop_node || qr_node)) return 0U;
    if(qr_node && (qr_node>=n || (turn_node && turn_node>=qr_node)))return 0U;
    if(qr_node) {
        const FusionPoint before=direction(p,qr_node-1U),after=direction(p,qr_node);
        const float dot=before.x_mm*after.x_mm+before.y_mm*after.y_mm;
        if(dot<0.0f)return 0U;
        curved_scan=dot<.9999f;
        side_to_north=curved_scan && fabsf(before.x_mm)>fabsf(before.y_mm) &&
            in->points[qr_node].y_mm==ZONE2_QR_Y_MM &&
            in->points[qr_node-1U].y_mm>=.5f*FIELD_GRID_SIZE_MM &&
            in->points[qr_node-1U].y_mm<=300.0f && after.x_mm==0.0f && after.y_mm>0.0f;
    }
    if(scan_node && scan_node<n) {
        const FusionPoint scan=in->points[scan_node];
        const FusionPoint before=in->points[scan_node-1U],after=in->points[scan_node+1U];
        lateral_scan=before.y_mm==scan.y_mm && after.y_mm==scan.y_mm &&
            fabsf(before.x_mm-scan.x_mm)==ZONE2_QR_STRAIGHT_SIDE_MM &&
            before.x_mm-scan.x_mm==scan.x_mm-after.x_mm;
    }
    for(i=0U;i<n;i++) {
        float heading=edge_heading(p,i,hold,goal,station_end_turns);
        if(!(p->lengths[i]>=.01f && p->lengths[i]<=4000.0f) ||
           ((checked || (side_to_north && (i==qr_node || i+1U==qr_node)) ||
             (lateral_scan && (i+1U>=scan_node-1U && i<=scan_node+1U))) &&
            !clear_line(p,i,body_extent(&in->config,heading),astar) &&
            !record_sweep_failure(diagnostic?&line_failures:0,ZONE2_ASTAR_SWEEP_LINE))) return 0U;
    }
    for(i=1U;i<n;i++) if(i!=stop_node && (i!=qr_node || curved_scan)) {
        const uint32_t rolling=(stationary || mode==RADAR_MOVING_ROUTE) &&
            (i==turn_node || i==turn_node2);
        float before=edge_heading(p,i-1U,hold,goal,station_end_turns);
        float after=edge_heading(p,i,hold,goal,station_end_turns);
        const uint32_t moving_qr=turn_node && qr_node;
        const uint32_t scan_corner=lateral_scan && (i+1U==scan_node || i==scan_node+1U);
        const uint32_t checked_corner=checked || scan_corner || (qr_node && (i==qr_node || i+1U==qr_node)) ||
            (mode==RADAR_QR_ROUTE && i==turn_node);
        const float trim_limit=i==qr_node?(side_to_north?150.0f:80.0f):scan_corner?40.0f:
            (moving_qr && (i+1U==qr_node || i==qr_node+1U)?60.0f:160.0f);
        select_corner(p,i,before,after,mode!=CHECKED_ROUTE,checked_corner,rolling,
            trim_limit,astar,&corners[i]);
        if(mode!=CHECKED_ROUTE && (rolling || checked_corner) && !corners[i].duration_ms)
            select_corner(p,i,before,after,1U,checked_corner,rolling,
                scan_corner?12.0f:.5f*trim_limit,astar,&corners[i]);
    }
    if(!stationary && ((turn_node && !corners[turn_node].duration_ms) ||
       (turn_node2 && !corners[turn_node2].duration_ms))) return 0U;
    if(curved_scan && !corners[qr_node].duration_ms)return 0U;
    if(qr_node && !curved_scan)corners[qr_node].speed=ZONE2_QR_SPEED_MM_S;
    for(;;) {
        uint32_t moving_yaw_tail=0U;
        attempt_failures=line_failures;
        plan_corner_speeds(p,corners,n);
        memset(r,0,sizeof(*r));
        r->hold_rad=hold*DEG_TO_RAD;
        if(!add_turn(p,r,in->points[0],start,wraps_deg(hold-start),mode,attempt_diagnostic,0U)) return 0U;
        drop=0U;
        for(i=0U;i<n;i++) {
            FusionPoint u=direction(p,i);
            FusionPoint a=add_scaled(in->points[i],u,corners[i].trim);
            FusionPoint b=add_scaled(in->points[i+1U],u,-corners[i+1U].trim);
            float heading=edge_heading(p,i,hold,goal,station_end_turns);
            const uint32_t qr_edge=qr_node && (i==qr_node || i+1U==qr_node);
            const uint32_t qr_slow=qr_edge && in->speed_mm_s[i]<=ZONE2_QR_SPEED_MM_S;
            const StraightProfile *profile=qr_slow?0:straight_profile(u,heading);
            const float length=norm(delta(a,b));
            const float normal_cap=fminf(in->speed_mm_s[i],edge_speed_cap(u,heading,profile!=0));
            const uint32_t scan_exit=qr_node && i==qr_node && (!curved_scan || side_to_north) &&
                u.y_mm>0.0f && a.y_mm<FIELD_GRID_SIZE_MM;
            const float cap=scan_exit?fminf(normal_cap,ZONE2_QR_SPEED_MM_S):normal_cap;
            const float entry=corners[i].speed,exit=corners[i+1U].speed;
            /* Reserve space for ordinary lines, blends and the possible end turn. */
            const uint32_t can_split=r->span_count+2U*(n-i)<ZONE2_MOTION_SPAN_COUNT;
            /* Round outwards to a whole millisecond at the QR corner's exit speed. */
            const uint32_t scan_ms=scan_exit && b.y_mm>FIELD_GRID_SIZE_MM && normal_cap>cap && can_split?
                (uint32_t)ceilf((FIELD_GRID_SIZE_MM-a.y_mm)*1000.0f/(u.y_mm*entry)):0U;
            const float scan_length=(float)scan_ms*.001f*entry;
            const float rest=length-scan_length;
            const uint32_t split_scan=scan_ms && rest>=.01f &&
                (fit_s_line(rest,entry,exit,normal_cap,profile,&span) ||
                 fit_line(rest,entry,exit,normal_cap,&span));
            if(!split_scan && scan_exit && entry==cap && exit==cap) {
                const uint32_t duration_ms=(uint32_t)ceilf(length*1000.0f/cap);
                constant_line(duration_ms,length*1000.0f/(float)duration_ms,&span);
            } else if(!split_scan &&
               !(scan_exit && qr_edge && fmaxf(entry,exit)<=cap &&
                 fit_single_ramp_line(length,entry,exit,&span)) &&
               !(profile && fit_s_line(length,entry,exit,cap,profile,&span)) &&
               !fit_line(length,entry,exit,cap,&span) &&
               !((qr_edge || (entry>0.0f && exit>0.0f)) && fmaxf(entry,exit)<=cap &&
                 fit_single_ramp_line(length,entry,exit,&span))) {
                drop=corners[i+1U].duration_ms?i+1U:i;
                if(!stationary && turn_node2 && (drop==turn_node || drop==turn_node2) && drop==i+1U)
                    drop=i;
                if(curved_scan && drop==qr_node) drop=i==qr_node?i+1U:i;
                if(!corners[drop].duration_ms || (!stationary && (drop==turn_node || drop==turn_node2))) {
                    r->section_count=0U;
                    return 0U;
                }
                break;
            }
            if(!split_scan && !profile && !qr_slow && length>=LONG_LINE_MIN_MM) {
                Zone2MotionSpan faster={0};
                if(fit_s_line(length,corners[i].speed,corners[i+1U].speed,cap,0,&faster) &&
                   faster.duration_ms<span.duration_ms) span=faster;
            }
            if(moving_yaw_tail) {
                const FusionPoint pair[2]={a,b};
                FusionConfig envelope=in->config;
                envelope.heading_budget_deg+=ZONE2_ROLLING_EXIT_ERROR_DEG;
                if(!sweep(in,pair,2U,body_extent(&envelope,heading),TRACK_MM,7U,astar) &&
                   !record_sweep_failure(attempt_diagnostic,ZONE2_ASTAR_SWEEP_YAW_TAIL)) {
                    r->section_count=0U;
                    return 0U;
                }
            }
            span.data.line.from=a;
            span.data.line.to=b;
            span.data.line.heading_rad=heading*DEG_TO_RAD;
            if(split_scan) {
                constant_line(scan_ms,entry,&scan_span);
                scan_span.data.line.from=a;
                span.data.line.from=add_scaled(a,u,scan_length);
                scan_span.data.line.to=span.data.line.from;
                scan_span.data.line.heading_rad=span.data.line.heading_rad;
                push_span(r,&scan_span);
            }
            push_span(r,&span);
            if(corners[i+1U].duration_ms) {
                span.kind=SPAN_BLEND;
                span.duration_ms=corners[i+1U].duration_ms;
                corner_controls(p,i+1U,corners[i+1U].trim,mode!=CHECKED_ROUTE,
                    span.data.blend.control);
                span.data.blend.start_rad=heading*DEG_TO_RAD;
                span.data.blend.delta_rad=wraps_deg(edge_heading(p,i+1U,hold,goal,station_end_turns)-heading)*DEG_TO_RAD;
                if(span.data.blend.delta_rad!=0.0f)moving_yaw_tail=1U;
                push_span(r,&span);
            } else if(i+1U!=qr_node) {
                moving_yaw_tail=0U;
                finish_section(r);
                if(stationary && (i+1U==turn_node || i+1U==turn_node2)) {
                    const float after=edge_heading(p,i+1U,hold,goal,station_end_turns);
                    if(!add_turn(p,r,in->points[i+1U],heading,wraps_deg(after-heading),mode,attempt_diagnostic,0U)) {
                        r->section_count=0U;
                        return 0U;
                    }
                } else if(i+1U<n) r->duration_ms+=2U*REF_BATCH_MS;
            }
        }
        if(!drop) break;
        corners[drop]=(Corner){0};
    }
    if(!first_moving_turn && !add_turn(p,r,in->points[n],hold,wraps_deg(goal-hold),mode,attempt_diagnostic,
        APP_ZONE2_LOCAL_ASTAR && in->identity.path_id>=3U?
        StationTurnWhite(in->identity.path_id,in->points[n].x_mm,in->points[n].y_mm):0U)) {
        r->section_count=0U;
        return 0U;
    }
    r->sections[r->section_count-1U].terminal=1U;
    if(diagnostic)*diagnostic=attempt_failures;
    return 1U;
}

uint32_t Zone2MotionReference_Prepare(const FusionPlan *p,Zone2MotionReference *r)
{
    return prepare_with_stop(p,r,0U,0U,0U,0);
}

static uint32_t return_stop_valid(const FusionPlan *p,uint32_t stop_node)
{
    return stop_node==1U && p && p->valid==1U && p->input.count>=3U &&
        (p->input.identity.path_id==3U || p->input.identity.path_id==6U) &&
        (p->input.identity.start_id==1U || p->input.identity.start_id==2U) &&
        fabsf(p->input.points[1].x_mm-FIELD_RAW_X_MM)<=0.01f &&
        fabsf(p->input.points[1].y_mm-FIELD_RAW_Y_MM)<=0.01f;
}

uint32_t Zone2MotionReference_PrepareWithStop(const FusionPlan *p,Zone2MotionReference *r,uint32_t stop_node)
{
    if(r) r->section_count=0U;
    return return_stop_valid(p,stop_node) && prepare_with_stop(p,r,stop_node,0U,0U,0);
}

/* CAN-owner scratch only. The measured start is retained in route->entry_from;
 * this validated prefix is executed, never used to rebase the odometry. */
static FusionInput parking_entry_input;
static FusionPlan parking_entry_plan;
static Zone2MotionReference parking_entry_reference;

/* Fuse the already verified start-cell entry with the radar path. A successful
 * moving turn owns the whole reference, so the entry gets no stop section. */
static uint32_t prepare_qr_departure_turn(const FusionPlan *p,Zone2MotionReference *r,
    const Zone2NavRoute *route,uint32_t stop_node,uint32_t qr_node,uint32_t *diagnostic)
{
    FusionInput *in=&parking_entry_input;
    const uint32_t scan=route->qr_edge+1U;
    uint32_t pass,node;
    if(!route->entry_needed || p->input.identity.start_id!=2U ||
       route->completed_legs!=2U || p->input.count>=FUSION_POINTS) return 0U;
    *in=p->input;
    memmove(in->points+1U,in->points,in->count*sizeof(in->points[0]));
    memmove(in->speed_mm_s+1U,in->speed_mm_s,(in->count-1U)*sizeof(in->speed_mm_s[0]));
    in->points[0]=route->entry_from;
    in->count++;
    /* Prefer a radar interior corner. The entry bend is already on the route. */
    for(pass=0U;pass<2U;pass++) {
        for(node=pass?1U:2U;node<(pass?2U:scan);node++) {
            if(node>1U && !(route->corner_mask&(1UL<<(node-1U))))continue;
            if(FusionReference_PrepareRadar(&parking_entry_plan,in,node,0U) &&
               prepare_with_stop(&parking_entry_plan,r,stop_node?stop_node+1U:0U,
                   RADAR_QR_ROUTE,qr_node?scan:0U,diagnostic)) return 1U;
        }
    }
    return 0U;
}

uint32_t Zone2MotionReference_CanRollFromTurn(const Zone2MotionReference *r,
    uint32_t section,FusionPoint position,float live_deg,float odom_deg,float rate_dps)
{
    const Zone2MotionSpan *turn;
    float target,error,limit,rate_limit;
    uint32_t certified;
    if(!r || section>=r->section_count || section+1U>=r->section_count) return 0U;
    certified=r->sections[section].rolling_turn_exit;
    if(!certified)return 0U;
    turn=&r->spans[r->sections[section].first_span];
    target=(turn->data.turn.start_rad+turn->data.turn.delta_rad)/DEG_TO_RAD;
    error=wraps_deg(target-live_deg);
    if(certified==ZONE2_RADAR_STATIONARY_TURN)
        return fabsf(error)<=1.0f && fabsf(rate_dps)<=1.5f;
    limit=certified==2U?ZONE2_ROLLING_EXIT_ERROR_DEG:1.0f;
    rate_limit=certified==2U?ZONE2_ROLLING_EXIT_RATE_DPS:1.5f;
    return fabsf(error)<=limit && fabsf(wraps_deg(target-odom_deg))<=limit &&
        fabsf(rate_dps)<=rate_limit && (certified==1U || error*rate_dps>=0.0f) &&
        norm(delta(position,turn->data.turn.center))<=2.5f;
}

static uint32_t clear_turn_exit(const FusionInput *in,const Zone2MotionReference *r,
    const Zone2MotionSection *line,FusionPoint extent)
{
    uint32_t i;
    for(i=0U;i<line->span_count;i++) {
        const Zone2MotionSpan *span=&r->spans[line->first_span+i];
        if(span->kind==SPAN_BLEND) {
            if(span->data.blend.delta_rad!=0.0f)
                extent=turning_extent(&in->config);
            if(!sweep(in,span->data.blend.control,6U,extent,TRACK_MM,7U,0U)) return 0U;
        } else if(span->kind==SPAN_LINE || span->kind==SPAN_S_LINE) {
            const FusionPoint pair[2]={span->data.line.from,span->data.line.to};
            if(!sweep(in,pair,2U,extent,TRACK_MM,7U,0U)) return 0U;
        } else return 0U;
    }
    return 1U;
}

static void certify_turn_exits(const FusionInput *in,Zone2MotionReference *r,uint32_t trusted_radar)
{
    uint32_t i;
    for(i=0U;i+1U<r->section_count;i++) {
        Zone2MotionSection *section=&r->sections[i];
        const Zone2MotionSection *line=&r->sections[i+1U];
        const Zone2MotionSpan *turn=&r->spans[section->first_span];
        const Zone2MotionSpan *first=&r->spans[line->first_span];
        FusionConfig envelope=in->config;
        float target;
        if(section->terminal || section->span_count!=1U || turn->kind!=SPAN_TURN ||
           !line->span_count || (first->kind!=SPAN_LINE && first->kind!=SPAN_S_LINE) ||
           norm(delta(turn->data.turn.center,first->data.line.from))>=.01f) continue;
        target=(turn->data.turn.start_rad+turn->data.turn.delta_rad)/DEG_TO_RAD;
        envelope.heading_budget_deg+=ZONE2_ROLLING_EXIT_ERROR_DEG;
        if(!trusted_radar && clear_turn_exit(in,r,line,body_extent(&envelope,target))) {
            section->rolling_turn_exit=2U;
        } else {
            envelope.heading_budget_deg=in->config.heading_budget_deg+1.0f;
            if(trusted_radar || clear_turn_exit(in,r,line,body_extent(&envelope,target)))
                section->rolling_turn_exit=1U;
        }
    }
}

static uint32_t prepare_radar_moving_turns(const FusionPlan *p,Zone2MotionReference *r,
    const Zone2NavRoute *route,uint32_t *diagnostic)
{
    const FusionInput *in=&p->input;
    const float change=fabsf(wraps_deg(in->config.goal_heading_deg-in->config.start_heading_deg));
    uint32_t first,second;
    if(change<89.999f || !route->corner_mask)return 0U;
    if(change>=179.999f) {
        for(first=1U;first+1U<in->count;first++) {
            if(!(route->corner_mask&(1UL<<first)))continue;
            for(second=first+1U;second+1U<in->count;second++) {
                if(!(route->corner_mask&(1UL<<second)))continue;
                if(FusionReference_PrepareRadar(&parking_entry_plan,in,first,second) &&
                   prepare_with_stop(&parking_entry_plan,r,0U,RADAR_MOVING_ROUTE,0U,diagnostic))return 1U;
            }
        }
        /* With one useful corner, take the other quarter-turn at departure. */
        for(second=1U;second+1U<in->count;second++) {
            if(!(route->corner_mask&(1UL<<second)))continue;
            if(FusionReference_PrepareRadar(&parking_entry_plan,in,0U,second) &&
               prepare_with_stop(&parking_entry_plan,r,0U,RADAR_MOVING_ROUTE,0U,diagnostic))return 1U;
        }
        return 0U;
    }
    for(first=1U;first+1U<in->count;first++) {
        if(!(route->corner_mask&(1UL<<first)))continue;
        if(FusionReference_PrepareRadar(&parking_entry_plan,in,first,0U) &&
           prepare_with_stop(&parking_entry_plan,r,0U,RADAR_MOVING_ROUTE,0U,diagnostic))return 1U;
    }
    return 0U;
}

static uint32_t prepare_route(const FusionPlan *p,Zone2MotionReference *r,
    const Zone2NavRoute *route,uint32_t *diagnostic)
{
    FusionCheck check;
    uint32_t entry_diagnostic=0U;
    uint32_t i,spans,sections,stop_node,qr_node,mode;
    stop_node=route->qr_stop?route->qr_edge:route->return_stop_node;
    qr_node=route->qr_stop?0U:route->qr_edge;
    mode=route->visited_mask?(route->qr_edge?RADAR_QR_ROUTE:RADAR_STATIONARY_ROUTE):CHECKED_ROUTE;
    if(mode==RADAR_STATIONARY_ROUTE && APP_ZONE2_LOCAL_ASTAR)
        mode=RADAR_CHECKED_ROUTE;
    if(route->qr_edge && prepare_qr_departure_turn(p,r,route,stop_node,qr_node,diagnostic)) return 1U;
    if(APP_ZONE2_LOCAL_ASTAR && route->visited_mask && !route->qr_edge && !stop_node &&
       StationTurnWhite(p->input.identity.path_id,p->input.points[p->input.count-1U].x_mm,
           p->input.points[p->input.count-1U].y_mm)) {
        /* These arrivals must finish with the turn at the specified parking
         * point. Do not fall back to rolling turns or ignore other sweeps. */
        if(!prepare_with_stop(p,r,stop_node,RADAR_STATION_END_TURNS_ROUTE,qr_node,0))return 0U;
    } else if(!(APP_ZONE2_LOCAL_ASTAR && route->visited_mask && !route->qr_edge &&
         !stop_node && prepare_radar_moving_turns(p,r,route,diagnostic)) &&
       !prepare_with_stop(p,r,stop_node,mode,qr_node,diagnostic)) {
        if(mode!=RADAR_CHECKED_ROUTE ||
           !prepare_with_stop(p,r,stop_node,RADAR_STATION_END_TURNS_ROUTE,qr_node,diagnostic)) return 0U;
    }
    if(mode==CHECKED_ROUTE || mode==RADAR_QR_ROUTE) certify_turn_exits(&p->input,r,mode==RADAR_QR_ROUTE);
    if(!route->entry_needed)return 1U;
    parking_entry_input=p->input;parking_entry_input.count=2U;
    parking_entry_input.points[0]=route->entry_from;parking_entry_input.points[1]=route->entry_to;
    parking_entry_input.config.goal_heading_deg=parking_entry_input.config.start_heading_deg;
    parking_entry_input.speed_mm_s[0]=p->input.speed_mm_s[0];
    if(!(mode==CHECKED_ROUTE?FusionReference_Prepare(&parking_entry_plan,&parking_entry_input,&check):
         FusionReference_PrepareRadar(&parking_entry_plan,&parking_entry_input,0U,0U)) ||
       !prepare_with_stop(&parking_entry_plan,&parking_entry_reference,0U,mode,0U,
           diagnostic?&entry_diagnostic:0))return 0U;
    spans=parking_entry_reference.span_count;sections=parking_entry_reference.section_count;
    if(r->span_count+spans>ZONE2_MOTION_SPAN_COUNT ||
       r->section_count+sections>ZONE2_MOTION_SECTION_COUNT)return 0U;
    memmove(r->spans+spans,r->spans,r->span_count*sizeof(r->spans[0]));
    memmove(r->sections+sections,r->sections,r->section_count*sizeof(r->sections[0]));
    for(i=sections;i<r->section_count+sections;i++)r->sections[i].first_span+=spans;
    memcpy(r->spans,parking_entry_reference.spans,spans*sizeof(r->spans[0]));
    memcpy(r->sections,parking_entry_reference.sections,sections*sizeof(r->sections[0]));
    for(i=0U;i<sections;i++)r->sections[i].terminal=0U;
    r->span_count+=spans;r->section_count+=sections;r->duration_ms+=parking_entry_reference.duration_ms;
    if(entry_diagnostic)*diagnostic|=entry_diagnostic|ZONE2_ASTAR_SWEEP_ENTRY;
    return 1U;
}

/* Start a direct QR approach only after any required in-place turn passes clearance. */
static uint32_t prepare_direct_qr(FusionPlan *p,Zone2MotionReference *r,Zone2NavRoute *route)
{
    FusionInput *in=&parking_entry_input;
    const uint32_t scan=route->qr_edge;
    const float heading=p->input.config.goal_heading_deg;
    const uint32_t turn=fabsf(wraps_deg(heading-p->input.config.start_heading_deg))>.001f;
    const uint32_t prefix=1U+turn;
    const FusionPoint start=route->entry_needed?route->entry_from:p->input.points[0];
    uint32_t i;
    if(!scan || scan+1U>=p->input.count || route->completed_legs!=2U) return 0U;

    *in=p->input;
    in->points[0]=start;
    in->points[1]=p->input.points[scan];
    in->count=2U;
    if(turn && !clear_disk_hull(in,point_bounds(&start,1U),turning_extent(&in->config).x_mm,
                                EDGE_TRACK_MM,APP_ZONE2_LOCAL_ASTAR)) return 0U;
    if(!FusionReference_PrepareRadar(&parking_entry_plan,in,0U,0U) ||
       !clear_line(&parking_entry_plan,0U,body_extent(&in->config,heading),APP_ZONE2_LOCAL_ASTAR) ||
       !prepare_with_stop(&parking_entry_plan,&parking_entry_reference,0U,RADAR_QR_ROUTE,0U,0) ||
       parking_entry_reference.section_count!=prefix || parking_entry_reference.span_count!=prefix) return 0U;

    *in=p->input;
    for(i=scan;i<p->input.count;i++) {
        in->points[i-scan]=p->input.points[i];
        if(i+1U<p->input.count)in->speed_mm_s[i-scan]=p->input.speed_mm_s[i];
    }
    in->count=p->input.count-scan;
    in->config.start_heading_deg=heading;
    if(!FusionReference_PrepareRadar(&parking_entry_plan,in,0U,0U) ||
       !prepare_with_stop(&parking_entry_plan,r,0U,RADAR_QR_ROUTE,0U,0) ||
       r->span_count+prefix>ZONE2_MOTION_SPAN_COUNT ||
       r->section_count+prefix>ZONE2_MOTION_SECTION_COUNT)
        return 0U;

    memmove(in->points+1U,in->points,in->count*sizeof(in->points[0]));
    memmove(in->speed_mm_s+1U,in->speed_mm_s,(in->count-1U)*sizeof(in->speed_mm_s[0]));
    in->points[0]=start;
    in->speed_mm_s[0]=p->input.speed_mm_s[0];
    in->count++;
    in->config.start_heading_deg=p->input.config.start_heading_deg;
    if(!FusionReference_PrepareRadar(&parking_entry_plan,in,0U,0U))return 0U;
    *p=parking_entry_plan;
    route->reference=*in;
    route->entry_needed=0U;
    route->corner_mask=(route->corner_mask>>scan)<<1U;
    route->qr_edge=1U;
    route->qr_stop=1U;

    memmove(r->spans+prefix,r->spans,r->span_count*sizeof(r->spans[0]));
    memmove(r->sections+prefix,r->sections,r->section_count*sizeof(r->sections[0]));
    memcpy(r->spans,parking_entry_reference.spans,prefix*sizeof(r->spans[0]));
    memcpy(r->sections,parking_entry_reference.sections,prefix*sizeof(r->sections[0]));
    r->sections[prefix-1U].terminal=0U;
    r->span_count+=prefix;
    r->section_count+=prefix;
    r->duration_ms+=parking_entry_reference.duration_ms;
    for(i=prefix;i<r->section_count;i++)r->sections[i].first_span+=prefix;
    return 1U;
}

uint32_t Zone2MotionReference_PrepareRoute(FusionPlan *p,Zone2MotionReference *r,
    Zone2NavRoute *route)
{
    uint32_t diagnostic=0U;
    if(!r) return 0U;
    r->section_count=0U;
    if(!route || !p || p->valid!=1U || p->input.count<2U || p->input.count>FUSION_POINTS ||
       (route->return_stop_node && !return_stop_valid(p,route->return_stop_node))) return 0U;
    if(prepare_direct_qr(p,r,route) || prepare_route(p,r,route,0))return 1U;
    /* Keep the A* waypoints and motion fit when only the sweep model rejects. */
    if(APP_ZONE2_LOCAL_ASTAR && route->visited_mask &&
       prepare_route(p,r,route,&diagnostic) && diagnostic) {
        g_zone2_astar_sweep_fallback_run_id=p->input.identity.run_id;
        g_zone2_astar_sweep_fallback_path_id=p->input.identity.path_id;
        g_zone2_astar_sweep_fallback_mask=diagnostic;
        return 1U;
    }
    r->section_count=0U;
    return 0U;
}

#if APP_ZONE2_RADAR_NAV_ENABLE && APP_ZONE2_MISSION_ENABLE
uint32_t Zone2MotionReference_PrepareDeparture(const FusionPlan *p,Zone2MotionReference *r,
    FusionPoint position,float live_deg,float aligned_deg)
{
    const float target=wraps_deg(p->input.config.start_heading_deg);
    const float live_error=wraps_deg(live_deg-target);
    const float aligned_error=live_error+wraps_deg(aligned_deg-live_deg);
    const float lower=fminf(0.0f,fminf(live_error,aligned_error));
    const float upper=fmaxf(0.0f,fmaxf(live_error,aligned_error));
    FusionConfig envelope=p->input.config;
    const Zone2MotionSpan *first=&r->spans[0];
    const uint32_t turns=fabsf(live_error)>90.0f?2U:1U;
    uint32_t i;
    if(fabsf(live_error)<=2.0f && fabsf(aligned_error)<=2.0f)return 1U;
    if(!r->section_count || !r->span_count)return 0U;
    if(first->kind==SPAN_TURN) {
        const float first_target=(first->data.turn.start_rad+first->data.turn.delta_rad)/DEG_TO_RAD;
        if(fabsf(wraps_deg(first_target-live_deg))<=90.0f &&
           fabsf(wraps_deg(first_target-aligned_deg))<=90.0f)return 1U;
    }
    if(r->span_count+turns>ZONE2_MOTION_SPAN_COUNT ||
       r->section_count+turns>ZONE2_MOTION_SECTION_COUNT)return 0U;
    envelope.heading_budget_deg+=0.5f*(upper-lower);
    if(!clear_hull(&p->input,point_bounds(&position,1U),body_extent(&envelope,target+0.5f*(lower+upper)),
                   TRACK_MM+.5f,0U,0U))

    /* Same motion session; the certified exit launches the line during yaw settling. */
    memmove(r->spans+turns,r->spans,r->span_count*sizeof(r->spans[0]));
    memmove(r->sections+turns,r->sections,r->section_count*sizeof(r->sections[0]));
    for(i=turns;i<r->section_count+turns;i++)r->sections[i].first_span+=turns;
    for(i=0U;i<turns;i++) {
        const float delta=-live_error/(float)turns;
        const float start=target+live_error+(float)i*delta;
        r->spans[i]=(Zone2MotionSpan){240U,SPAN_TURN,0U,
            {.turn={position,start*DEG_TO_RAD,delta*DEG_TO_RAD}}};
        r->sections[i]=(Zone2MotionSection){240U,i,1U,0U,(start+delta)*DEG_TO_RAD,0U};
    }
    r->section_count+=turns;
    r->span_count+=turns;
    r->duration_ms+=240U*turns;
    certify_turn_exits(&p->input,r,0U);
    return 1U;
}
#endif

static float ramp_area(float u)
{
    return u*u*u*(1.0f-.5f*u);
}

static float s_ramp_area(float time,float duration,float blend,float from,float to)
{
    const float t=fminf(fmaxf(time,0.0f),duration);
    const float b=fminf(blend,.5f*duration);
    const float x=fmaxf(0.0f,t-b),y=fmaxf(0.0f,t-(duration-b));
    if(b<=0.0f)return from*t;
    return from*t+(to-from)*(t*t*t-x*x*x-y*y*y)/(6.0f*b*(duration-b));
}

static FusionPoint sample_span(const Zone2MotionSpan *span,float t,float *heading)
{
    float end=(float)span->duration_ms*.001f;
    float u=t/end;
    if(span->kind==SPAN_TURN) {
        *heading=span->data.turn.start_rad+span->data.turn.delta_rad*blend_progress(u);
        return span->data.turn.center;
    }
    if(span->kind==SPAN_BLEND) {
        *heading=span->data.blend.start_rad+span->data.blend.delta_rad*blend_progress(u);
        return sample_blend(span->data.blend.control,u);
    }
    *heading=span->data.line.heading_rad;
    if(t<=0.0f) return span->data.line.from;
    if(t>=end) return span->data.line.to;
    if(span->kind==SPAN_LINE && !span->ramp_ms) {
        const float rise=span->data.line.rise_s,fall=span->data.line.fall_s;
        const float cruise=span->data.line.cruise;
        FusionPoint d=delta(span->data.line.from,span->data.line.to);
        const float x=rise?fminf(t/rise,1.0f):0.0f;
        const float y=fall?fmaxf((t-(end-fall))/fall,0.0f):0.0f;
        const float s=rise*(span->data.line.entry*x+(cruise-span->data.line.entry)*ramp_area(x))+
            cruise*(fminf(t,end-fall)-fminf(t,rise))+fall*(cruise*y+(span->data.line.exit-cruise)*ramp_area(y));
        return add_scaled(span->data.line.from,d,s/norm(d));
    }
    if(span->kind==SPAN_S_LINE) {
        const float entry=span->data.line.entry,cruise=span->data.line.cruise,exit=span->data.line.exit;
        const float rise=span->data.line.rise_s,fall=span->data.line.fall_s;
        const float cruise_s=end-rise-fall;
        FusionPoint d=delta(span->data.line.from,span->data.line.to);
        float s=s_ramp_area(t,rise,span->data.line.rise_blend_s,entry,cruise)
            +cruise*fminf(cruise_s,fmaxf(0.0f,t-rise))
            +s_ramp_area(t-rise-cruise_s,fall,span->data.line.fall_blend_s,cruise,exit);
        return add_scaled(span->data.line.from,d,s/norm(d));
    }
    {
        FusionPoint d=delta(span->data.line.from,span->data.line.to);
        float b=(float)span->ramp_ms*.001f,f=end-2.0f*b;
        float entry=span->data.line.entry,cruise=span->data.line.cruise,exit=span->data.line.exit;
        float x=fminf(1.0f,t/b),y=fmaxf(0.0f,fminf(1.0f,(t-b-f)/b));
        float s=b*(entry*x+(cruise-entry)*ramp_area(x)+cruise*y+(exit-cruise)*ramp_area(y))
            +cruise*fmaxf(0.0f,fminf(f,t-b));
        return add_scaled(span->data.line.from,d,s/norm(d));
    }
}

uint32_t Zone2MotionReference_TurnTargets(const Zone2MotionReference *r,
    uint32_t section,int32_t batch_ms,float *target_rad,float *previous_rad)
{
    const Zone2MotionSection *s;
    uint32_t i,elapsed=0U,found=0U;
    if(!r || !target_rad || section>=r->section_count || batch_ms<0)return 0U;
    s=&r->sections[section];
    for(i=0U;i<s->span_count;i++) {
        const Zone2MotionSpan *span=&r->spans[s->first_span+i];
        if((uint32_t)batch_ms<elapsed)break;
        if(span->kind==SPAN_TURN) {
            *target_rad=span->data.turn.start_rad+span->data.turn.delta_rad;
            if(previous_rad) *previous_rad=*target_rad;
            return 1U;
        }
        if(span->kind==SPAN_BLEND && span->data.blend.delta_rad!=0.0f) {
            float target=span->data.blend.start_rad+span->data.blend.delta_rad;
            if(previous_rad) *previous_rad=found?*target_rad:target;
            *target_rad=target;
            if((uint32_t)batch_ms<elapsed+span->duration_ms)return 1U;
            found=2U;
        }
        elapsed+=span->duration_ms;
    }
    return found;
}

uint32_t Zone2MotionReference_TurnTarget(const Zone2MotionReference *r,
    uint32_t section,int32_t batch_ms,float *target_rad)
{
    return Zone2MotionReference_TurnTargets(r,section,batch_ms,target_rad,0);
}

static const Zone2MotionSpan *find_span(const Zone2MotionReference *r,uint32_t section,
    int32_t elapsed_ms,uint32_t *within)
{
    const Zone2MotionSection *s=&r->sections[section];
    uint32_t i,t=elapsed_ms<0?0U:(uint32_t)elapsed_ms;
    if(t>s->duration_ms)t=s->duration_ms;
    for(i=0U;i+1U<s->span_count;i++) {
        const Zone2MotionSpan *span=&r->spans[s->first_span+i];
        if(t<span->duration_ms)break;
        t-=span->duration_ms;
    }
    *within=t;
    return &r->spans[s->first_span+i];
}

int32_t Zone2MotionReference_StraightDirection(const Zone2MotionReference *r,uint32_t section,
    int32_t from_ms,int32_t through_ms)
{
    const Zone2MotionSpan *span;
    uint32_t within;
    if(!r || section>=r->section_count)return 0;
    span=find_span(r,section,from_ms,&within);
    return span->kind==SPAN_S_LINE && span==find_span(r,section,through_ms,&within)?
        span->data.line.straight_direction:0;
}

uint32_t Zone2MotionReference_Sample(const Zone2MotionReference *r,uint32_t section,
    int32_t elapsed_ms,FusionMotionVector *pose)
{
    const Zone2MotionSpan *span;
    FusionPoint point;
    uint32_t t;
    float heading;
    if(!r || !pose || section>=r->section_count) return 0U;
    span=find_span(r,section,elapsed_ms,&t);
    heading=r->sections[section].hold_rad;
    point=sample_span(span,(float)t*.001f,&heading);
    *pose=(FusionMotionVector){point.x_mm,point.y_mm,heading};
    return 1U;
}
