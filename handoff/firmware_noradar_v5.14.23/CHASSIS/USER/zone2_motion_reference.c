#include "zone2_motion_reference.h"
#include "vehicle_tuning.h"
#include <math.h>
#include <string.h>

#define DEG_TO_RAD 0.01745329251994329577f
#define REF_BATCH_MS FUSION_MOTION_FEEDBACK_PERIOD_MS
#define REF_BATCH_S 0.08f
#define REF_SPEED 1700.0f
#define REF_ACCEL 2500.0f
#define REF_JERK 12000.0f
#define LONG_LINE_SPEED 1700.0f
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

static float edge_speed_cap(FusionPoint unit,float hold_deg)
{
    float angle=hold_deg*DEG_TO_RAD;
    float forward=fabsf(unit.x_mm*cosf(angle)+unit.y_mm*sinf(angle));
    float lateral=fabsf(-unit.x_mm*sinf(angle)+unit.y_mm*cosf(angle));
    float cap=1697.0563f;
    if(forward>1.0e-6f) cap=fminf(cap,1600.0f/forward);
    if(lateral>1.0e-6f) cap=fminf(cap,1200.0f/lateral);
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

static uint32_t clear_hull(const FusionInput *in,const FusionPoint *p,
    uint32_t count,FusionPoint extent,float tracking)
{
    static const FusionBox yellow[4]={{550,550,1000,1000},{550,1400,1000,1850},
        {1400,550,1850,1000},{1400,1400,1850,1850}};
    FusionBox hull={p[0].x_mm,p[0].y_mm,p[0].x_mm,p[0].y_mm};
    uint32_t i,extension=FusionReference_Return2Corridor(in,p[0]);
    for(i=1U;i<count;i++) {
        extension=extension && FusionReference_Return2Corridor(in,p[i]);
        hull.min_x=fminf(hull.min_x,p[i].x_mm);
        hull.min_y=fminf(hull.min_y,p[i].y_mm);
        hull.max_x=fmaxf(hull.max_x,p[i].x_mm);
        hull.max_y=fmaxf(hull.max_y,p[i].y_mm);
    }
    hull.min_x-=extent.x_mm+tracking;
    hull.min_y-=extent.y_mm+tracking;
    hull.max_x+=extent.x_mm+tracking;
    hull.max_y+=extent.y_mm+tracking;
    if(hull.min_x<=(extension?FIELD_RETURN2_SWEEP_MIN_X_MM:0.0f) || hull.min_y<=0.0f ||
       hull.max_x>=FIELD_SIZE_MM || hull.max_y>=FIELD_SIZE_MM) return 0U;
    if(!FusionReference_SourceDirect(in))
        for(i=0U;i<4U;i++) {
            FusionBox box=yellow[i];
            if(i==1U && FusionReference_SecondStorageCrossing(in))
                box.max_y=FIELD_STORAGE_SECOND_YELLOW_MAX_Y_MM;
            if(box_overlap(hull,box)) return 0U;
        }
    for(i=0U;i<in->box_count;i++) if(box_overlap(hull,in->boxes[i])) return 0U;
    return 1U;
}

static uint32_t sweep(const FusionInput *in,const FusionPoint *p,uint32_t count,
    FusionPoint extent,float tracking,uint32_t depth)
{
    FusionPoint work[6],left[6],right[6];
    uint32_t i,n;
    if(clear_hull(in,p,count,extent,tracking)) return 1U;
    if(!depth) return 0U;
    memcpy(work,p,count*sizeof(*p));
    for(n=count;n>0U;n--) {
        left[count-n]=work[0];
        right[n-1U]=work[n-1U];
        for(i=0U;i+1U<n;i++) work[i]=add_scaled(work[i],delta(work[i],work[i+1U]),.5f);
    }
    return sweep(in,left,count,extent,tracking,depth-1U) &&
           sweep(in,right,count,extent,tracking,depth-1U);
}

static uint32_t clear_line(const FusionPlan *p,uint32_t i,FusionPoint ext)
{
    FusionPoint pair[2]={p->input.points[i],p->input.points[i+1U]};
    FusionPoint unit=direction(p,i),a=pair[0],b=pair[1];
    float len=p->lengths[i];
    uint32_t last=i+2U==p->input.count;
    if(i==0U) {
        float near=fminf(EDGE_LENGTH_MM,len);
        pair[1]=add_scaled(a,unit,near);
        if(!sweep(&p->input,pair,2U,ext,EDGE_TRACK_MM,7U)) return 0U;
        a=pair[1];
        if(near==len) return 1U;
    }
    if(last) {
        float near=fminf(EDGE_LENGTH_MM,norm(delta(a,b)));
        pair[0]=add_scaled(b,unit,-near);
        pair[1]=b;
        if(!sweep(&p->input,pair,2U,ext,EDGE_TRACK_MM,7U)) return 0U;
        b=pair[0];
        if(near>=norm(delta(a,pair[1]))) return 1U;
    }
    pair[0]=a;
    pair[1]=b;
    return sweep(&p->input,pair,2U,ext,TRACK_MM,7U);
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

static float s_ramp_time(float change)
{
    const float limit=REF_ACCEL/REF_JERK;
    if(change<=REF_ACCEL*limit) return 2.0f*sqrtf(change/REF_JERK);
    return change/REF_ACCEL+limit;
}

static float s_ramp_distance(float entry,float exit,float peak,float *rise,float *fall)
{
    *rise=s_ramp_time(peak-entry);
    *fall=s_ramp_time(peak-exit);
    return .5f*((entry+peak)*(*rise)+(exit+peak)*(*fall));
}

/* Exact join speed needs a millisecond duration instead of the ordinary 80 ms grid. */
static uint32_t fit_qr_line(float length,float entry,float exit,Zone2MotionSpan *span)
{
    const float cruise=ZONE2_QR_SPEED_MM_S;
    const float minimum=fminf(entry,exit);
    const float change=cruise-minimum;
    const float minimum_ramp=fmaxf(1.5f*change/REF_ACCEL,sqrtf(6.0f*change/REF_JERK));
    float seconds,ramp;
    if(change<=0.0f || fmaxf(entry,exit)!=cruise || length<.5f*(minimum+cruise)*minimum_ramp)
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

static void fit_long_line(FusionPoint d,float length,float cap,Zone2MotionSpan *span)
{
    const float entry=span->data.line.entry,exit=span->data.line.exit;
    const float minimum=fmaxf(entry,exit);
    float lo=minimum,hi=fminf(cap,LONG_LINE_SPEED),peak,rise,fall,dist,seconds;
    uint32_t i,duration_ms;
    (void)d;
    if(length<.01f ||
       hi<=minimum || s_ramp_distance(entry,exit,lo,&rise,&fall)>length) return;

    /* Find the fastest feasible peak and fit its exact millisecond duration. */
    if(s_ramp_distance(entry,exit,hi,&rise,&fall)<=length) lo=hi;
    else for(i=0U;i<24U;i++) {
        peak=.5f*(lo+hi);
        if(s_ramp_distance(entry,exit,peak,&rise,&fall)<=length) lo=peak;
        else hi=peak;
    }
    dist=s_ramp_distance(entry,exit,lo,&rise,&fall);
    if(lo<=0.0f) return;
    seconds=rise+fall+(length-dist)/lo;
    duration_ms=(uint32_t)ceilf(fmaxf(seconds,2.0f*REF_BATCH_S)*1000.0f);
    if(duration_ms>=span->duration_ms) return;
    seconds=(float)duration_ms*.001f;
    hi=lo;
    lo=minimum;
    for(i=0U;i<24U;i++) {
        peak=.5f*(lo+hi);
        dist=s_ramp_distance(entry,exit,peak,&rise,&fall);
        if(dist+peak*(seconds-rise-fall)<length) lo=peak;
        else hi=peak;
    }
    peak=.5f*(lo+hi);
    dist=s_ramp_distance(entry,exit,peak,&rise,&fall);
    if(seconds<rise+fall || fabsf(dist+peak*(seconds-rise-fall)-length)>.005f) return;
    span->kind=SPAN_S_LINE;
    span->duration_ms=duration_ms;
    span->data.line.cruise=peak;
    span->data.line.rise_s=rise;
    span->data.line.fall_s=fall;
}

static void corner_controls(const FusionPlan *p,uint32_t node,float trim,FusionPoint control[6])
{
    FusionPoint c=p->input.points[node],a=direction(p,node-1U),b=direction(p,node);
    uint32_t i;
    for(i=0U;i<3U;i++) {
        control[i]=add_scaled(c,a,-trim*(float)(3U-i)/3.0f);
        control[3U+i]=add_scaled(c,b,trim*(float)(i+1U)/3.0f);
    }
}

static uint32_t controls_in_route_cell(const FusionPoint control[6],FusionPoint corner,uint32_t visited)
{
    uint32_t row=(uint32_t)(corner.y_mm/FIELD_GRID_SIZE_MM);
    uint32_t col=(uint32_t)(corner.x_mm/FIELD_GRID_SIZE_MM);
    uint32_t i;
    float x=(float)col*FIELD_GRID_SIZE_MM,y=(float)row*FIELD_GRID_SIZE_MM;
    if(row>=5U || col>=5U || !(visited&(1UL<<(row*5U+((row&1U)?4U-col:col))))) return 0U;
    for(i=0U;i<6U;i++)
        if(control[i].x_mm<=x || control[i].x_mm>=x+FIELD_GRID_SIZE_MM ||
           control[i].y_mm<=y || control[i].y_mm>=y+FIELD_GRID_SIZE_MM) return 0U;
    return 1U;
}

static void select_corner(const FusionPlan *p,uint32_t node,float before_heading,float after_heading,
    uint32_t visited,uint32_t turning_envelope,float trim_limit,Corner *out)
{
    FusionPoint a=direction(p,node-1U),b=direction(p,node);
    FusionPoint control[6];
    Zone2MotionSpan scratch;
    float before=p->lengths[node-1U],after=p->lengths[node];
    float turn=atan2f(a.x_mm*b.y_mm-a.y_mm*b.x_mm,a.x_mm*b.x_mm+a.y_mm*b.y_mm);
    float trim=fminf(trim_limit,.4f*fminf(before,after));
    float exit=after-trim-(node+2U<p->input.count?.4f*after:0.0f);
    float cap_a=fminf(edge_speed_cap(a,before_heading),p->input.speed_mm_s[node-1U]);
    float cap_b=fminf(edge_speed_cap(b,after_heading),p->input.speed_mm_s[node]);
    float yaw=wraps_deg(after_heading-before_heading)*DEG_TO_RAD;
    FusionPoint ext=body_extent(&p->input.config,before_heading);
    float cap=fminf(cap_a,cap_b);
    FusionPoint bisector=add_scaled(a,b,1.0f);
    float join,t,projection,projection_min,projection_max;
    uint32_t ticks,i;
    /* A collinear node may still carry an intentional heading-only blend.
     * Its six control points remain on the straight route; yaw changes while
     * translating without bending the centerline. */
    if((fabsf(turn)<1.0e-6f*DEG_TO_RAD && fabsf(yaw)<1.0e-6f) ||
       fabsf(turn)>150.0f*DEG_TO_RAD ||
       trim<8.0f || exit<CORNER_MIN_EXIT_MM || cap<12.0f) return;
    corner_controls(p,node,trim,control);
    if(visited && !controls_in_route_cell(control,p->input.points[node],visited)) return;
    if(yaw!=0.0f || turning_envelope) ext=turning_extent(&p->input.config);
    if(!sweep(&p->input,control,6U,ext,TRACK_MM,7U)) return;
    t=corner_duration(control,before_heading,&p->input.config.geometry,yaw,cap);
    join=5.0f*norm(delta(control[0],control[1]));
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
    if(yaw!=0.0f)t=fmaxf(t,2.08f);
    ticks=(uint32_t)ceilf(t/REF_BATCH_S);
    for(;;ticks++) {
        float v=join/((float)ticks*REF_BATCH_S);
        if(projection/((float)ticks*REF_BATCH_S)<12.0f) return;
        if(fit_line(before-trim,0.0f,v,cap_a,&scratch) &&
           fit_line(after-trim,v,0.0f,cap_b,&scratch)) {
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

static uint32_t add_turn(const FusionPlan *p,Zone2MotionReference *r,FusionPoint point,
    float heading,float turn)
{
    Zone2MotionSpan span={0};
    if(fabsf(turn)<.001f) return 1U;
    const float angle=fabsf(turn);
    const uint32_t second_source=FusionReference_SourceDirect(&p->input) && p->input.identity.path_id==6U;
    if(fabsf(angle-90.0f)>=.001f &&
       !(second_source && fabsf(turn+92.0f)<.001f) &&
       !(second_source && fabsf(turn+93.0f)<.001f) &&
       !(p->input.identity.path_id==7U && fabsf(turn-FIELD_COARSE_SECOND_DEPARTURE_TURN_DEG)<.001f))return 0U;
    if(p->input.identity.path_id==8U || FusionReference_SourceDirect(&p->input)) {
        if(!FusionReference_TurnDiskClear(&p->input,point,TRACK_MM+.5f))return 0U;
    } else if(!clear_hull(&p->input,&point,1U,turning_extent(&p->input.config),TRACK_MM+.5f))return 0U;
    span.kind=SPAN_TURN;
    span.duration_ms=(uint32_t)ceilf(2080.0f*fmaxf(angle,90.0f)/90.0f);
    span.data.turn.center=point;
    span.data.turn.start_rad=heading*DEG_TO_RAD;
    span.data.turn.delta_rad=turn*DEG_TO_RAD;
    push_span(r,&span);
    finish_section(r);
    return 1U;
}

static float edge_heading(const FusionPlan *p,uint32_t edge,float hold,float goal)
{
    if(p->heading_node2) {
        if(edge>=p->heading_node2) return goal;
        if(p->heading_node && edge>=p->heading_node) return p->middle_heading_deg;
    } else if(p->heading_node && edge>=p->heading_node) return goal;
    return hold;
}

static uint32_t prepare_with_stop(const FusionPlan *p,Zone2MotionReference *r,
    uint32_t stop_node,uint32_t visited,uint32_t qr_node)
{
    Corner corners[FUSION_POINTS]={0};
    Zone2MotionSpan span={0};
    const FusionInput *in;
    uint32_t i,n,drop,turn_node,turn_node2,first_moving_turn,storage_approach;
    float start,hold,goal;
    if(!r) return 0U;
    r->section_count=0U;
    if(!p || p->valid!=1U || p->input.count<2U || p->input.count>FUSION_POINTS ||
       p->input.box_count>FUSION_BOXES) return 0U;
    in=&p->input;
    n=in->count-1U;
    storage_approach=in->identity.path_id==4U || in->identity.path_id==7U;
    start=wraps_deg(in->config.start_heading_deg);
    hold=wraps_deg(p->hold_heading_deg);
    goal=wraps_deg(in->config.goal_heading_deg);
    turn_node=p->heading_node;
    turn_node2=p->heading_node2;
    first_moving_turn=turn_node?turn_node:turn_node2;
    if(turn_node && (turn_node>=n || turn_node==stop_node)) return 0U;
    if(turn_node2 && (turn_node2>=n || turn_node2<=turn_node ||
                      turn_node2==stop_node || qr_node)) return 0U;
    if(qr_node && (qr_node>=n || (turn_node && turn_node>=qr_node)))return 0U;
    if(qr_node) {
        const FusionPoint before=direction(p,qr_node-1U),after=direction(p,qr_node);
        if(before.x_mm*after.x_mm+before.y_mm*after.y_mm<.9999f)return 0U;
    }
    for(i=0U;i<n;i++) {
        float heading=edge_heading(p,i,hold,goal);
        if(!(p->lengths[i]>=.01f && p->lengths[i]<=4000.0f) ||
           !clear_line(p,i,body_extent(&in->config,heading))) return 0U;
    }
    for(i=1U;i<n;i++) if(i!=stop_node && i!=qr_node) {
        float before=edge_heading(p,i-1U,hold,goal);
        float after=edge_heading(p,i,hold,goal);
        const uint32_t moving_qr=turn_node && qr_node;
        /* Leave at least 100 mm of a 160 mm QR shim for the 400 mm/s ramp. */
        const float trim_limit=(storage_approach ||
            (moving_qr && (i+1U==qr_node || i==qr_node+1U)))?60.0f:
            ((i+1U==n && FusionReference_Return2Extension(in))?FIELD_RETURN2_JOIN_TRIM_MM:160.0f);
        select_corner(p,i,before,after,visited,
            (turn_node2 || moving_qr) && i>first_moving_turn,trim_limit,&corners[i]);
    }
    if((turn_node && !corners[turn_node].duration_ms) ||
       (turn_node2 && !corners[turn_node2].duration_ms)) return 0U;
    if(qr_node)corners[qr_node].speed=ZONE2_QR_SPEED_MM_S;
    for(;;) {
        memset(r,0,sizeof(*r));
        r->hold_rad=hold*DEG_TO_RAD;
        if(!add_turn(p,r,in->points[0],start,wraps_deg(hold-start))) return 0U;
        drop=0U;
        for(i=0U;i<n;i++) {
            FusionPoint u=direction(p,i);
            FusionPoint a=add_scaled(in->points[i],u,corners[i].trim);
            FusionPoint b=add_scaled(in->points[i+1U],u,-corners[i+1U].trim);
            FusionPoint d=delta(a,b);
            float heading=edge_heading(p,i,hold,goal);
            float length=norm(d),cap=fminf(in->speed_mm_s[i],edge_speed_cap(u,heading));
            if(!fit_line(length,corners[i].speed,corners[i+1U].speed,cap,&span) &&
               !((i==qr_node || i+1U==qr_node) && qr_node &&
                 fit_qr_line(length,corners[i].speed,corners[i+1U].speed,&span))) {
                drop=corners[i+1U].duration_ms?i+1U:i;
                if(turn_node2 && (drop==turn_node || drop==turn_node2) && drop==i+1U)
                    drop=i;
                if(!corners[drop].duration_ms || drop==turn_node || drop==turn_node2) {
                    r->section_count=0U;
                    return 0U;
                }
                break;
            }
            if(span.ramp_ms || span.kind!=SPAN_LINE)fit_long_line(d,length,cap,&span);
            span.data.line.from=a;
            span.data.line.to=b;
            span.data.line.heading_rad=heading*DEG_TO_RAD;
            push_span(r,&span);
            if(corners[i+1U].duration_ms) {
                span.kind=SPAN_BLEND;
                span.duration_ms=corners[i+1U].duration_ms;
                corner_controls(p,i+1U,corners[i+1U].trim,span.data.blend.control);
                span.data.blend.start_rad=heading*DEG_TO_RAD;
                span.data.blend.delta_rad=wraps_deg(edge_heading(p,i+1U,hold,goal)-heading)*DEG_TO_RAD;
                push_span(r,&span);
            } else if(i+1U!=qr_node) {
                finish_section(r);
                if(i+1U<n) r->duration_ms+=2U*REF_BATCH_MS;
            }
        }
        if(!drop) break;
        corners[drop]=(Corner){0};
    }
    if(!first_moving_turn && !add_turn(p,r,in->points[n],hold,wraps_deg(goal-hold))) {
        r->section_count=0U;
        return 0U;
    }
    r->sections[r->section_count-1U].terminal=1U;
    return 1U;
}

uint32_t Zone2MotionReference_Prepare(const FusionPlan *p,Zone2MotionReference *r)
{
    return prepare_with_stop(p,r,0U,0U,0U);
}

static uint32_t return_stop_valid(const FusionPlan *p,uint32_t stop_node)
{
    return stop_node==1U && p && p->valid==1U && p->input.count>=3U &&
        (p->input.identity.path_id==3U || p->input.identity.path_id==6U) &&
        (p->input.identity.start_id==1U || p->input.identity.start_id==2U) &&
        fabsf(p->input.points[1].x_mm-
              (p->input.identity.path_id==6U?FIELD_RAW_SECOND_X_MM:FIELD_RAW_X_MM))<=0.01f &&
        fabsf(p->input.points[1].y_mm-
              (p->input.identity.path_id==6U?FIELD_RAW_SECOND_Y_MM:FIELD_RAW_Y_MM))<=0.01f;
}

uint32_t Zone2MotionReference_PrepareWithStop(const FusionPlan *p,Zone2MotionReference *r,uint32_t stop_node)
{
    if(r) r->section_count=0U;
    return return_stop_valid(p,stop_node) && prepare_with_stop(p,r,stop_node,0U,0U);
}

/* CAN-owner scratch only. The measured start is retained in route->entry_from;
 * this validated prefix is executed, never used to rebase the odometry. */
static FusionInput parking_entry_input;
static FusionPlan parking_entry_plan;
static Zone2MotionReference parking_entry_reference;
/* The live heading may still be settling after the blend. Certify the actual
 * post-blend lines and control hulls for any heading before accepting it. */
static uint32_t clear_turn_tail(const FusionInput *in,const Zone2MotionReference *r)
{
    const FusionPoint extent=turning_extent(&in->config);
    uint32_t i,after_turn=0U;
    for(i=0U;i<r->span_count;i++) {
        const Zone2MotionSpan *span=&r->spans[i];
        if(span->kind==SPAN_BLEND && span->data.blend.delta_rad!=0.0f) {
            after_turn=1U;
        } else if(after_turn && span->kind==SPAN_BLEND) {
            if(!sweep(in,span->data.blend.control,6U,extent,TRACK_MM,7U))return 0U;
        } else if(after_turn && span->kind!=SPAN_TURN) {
            const FusionPoint line[2]={span->data.line.from,span->data.line.to};
            if(!sweep(in,line,2U,extent,TRACK_MM,7U))return 0U;
        }
    }
    return after_turn;
}

/* Fuse the already verified start-cell entry with the radar path. A successful
 * moving turn owns the whole reference, so the entry gets no stop section. */
static uint32_t prepare_qr_departure_turn(const FusionPlan *p,Zone2MotionReference *r,
    const Zone2NavRoute *route,uint32_t stop_node,uint32_t qr_node)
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
            if(FusionReference_PrepareHeadingAtNode(&parking_entry_plan,in,node,0) &&
               prepare_with_stop(&parking_entry_plan,r,stop_node?stop_node+1U:0U,
                   route->visited_mask,qr_node?scan:0U) &&
               clear_turn_tail(in,r)) return 1U;
        }
    }
    return 0U;
}

static uint32_t prepare_split_turn(const FusionInput *in,Zone2MotionReference *r,
    const Zone2NavRoute *route,uint32_t stop_node,uint32_t first,uint32_t second)
{
    FusionCheck check;
    int32_t direction;
    for(direction=-1;direction<=1;direction+=2) {
        if(FusionReference_PrepareSplitHeading(&parking_entry_plan,in,first,second,direction,&check) &&
           prepare_with_stop(&parking_entry_plan,r,stop_node,route->visited_mask,0U) &&
           clear_turn_tail(in,r)) return 1U;
    }
    return 0U;
}


static uint32_t prepare_split_route(const FusionInput *in,Zone2MotionReference *r,
    const Zone2NavRoute *route,uint32_t stop_node)
{
    uint32_t i,j;
    for(i=1U;i+1U<in->count;i++) {
        if(!(route->corner_mask&(1UL<<i)) || i==stop_node) continue;
        for(j=i+1U;j+1U<in->count;j++) {
            if((route->corner_mask&(1UL<<j)) && j!=stop_node &&
               prepare_split_turn(in,r,route,stop_node,i,j)) return 1U;
        }
    }
    for(i=1U;i+1U<in->count;i++) {
        if((route->corner_mask&(1UL<<i)) && i!=stop_node &&
           prepare_split_turn(in,r,route,stop_node,0U,i)) return 1U;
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
            if(!sweep(in,span->data.blend.control,6U,extent,TRACK_MM,7U)) return 0U;
        } else if(span->kind==SPAN_LINE || span->kind==SPAN_S_LINE) {
            const FusionPoint pair[2]={span->data.line.from,span->data.line.to};
            if(!sweep(in,pair,2U,extent,TRACK_MM,7U)) return 0U;
        } else return 0U;
    }
    return 1U;
}

static void certify_turn_exits(const FusionInput *in,Zone2MotionReference *r)
{
    uint32_t i;
    /* Leg 6 finishes the departure turn before straight translation. */
    if(in->identity.path_id==6U && FusionReference_SourceDirect(in))return;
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
        if(clear_turn_exit(in,r,line,body_extent(&envelope,target))) {
            section->rolling_turn_exit=2U;
        } else {
            envelope.heading_budget_deg=in->config.heading_budget_deg+1.0f;
            if(clear_turn_exit(in,r,line,body_extent(&envelope,target)))
                section->rolling_turn_exit=1U;
        }
    }
}

uint32_t Zone2MotionReference_PrepareRoute(const FusionPlan *p,Zone2MotionReference *r,
    Zone2NavRoute *route)
{
    FusionCheck check;
    uint32_t i,spans,sections,prepared=0U,stop_node,qr_node,storage_approach;
    const FusionPlan *fallback=p;
    if(!r) return 0U;
    r->section_count=0U;
    if(!route || !p || p->valid!=1U || p->input.count<2U || p->input.count>FUSION_POINTS ||
       (route->return_stop_node && !return_stop_valid(p,route->return_stop_node))) return 0U;
    stop_node=route->qr_stop?route->qr_edge:route->return_stop_node;
    storage_approach=p->input.identity.path_id==4U || p->input.identity.path_id==7U;
    qr_node=route->qr_stop?0U:route->qr_edge;
    if(route->qr_edge && prepare_qr_departure_turn(p,r,route,stop_node,qr_node)) return 1U;
    if(route->centerline_heading_split) {
        const float net=fabsf(wraps_deg(p->input.config.goal_heading_deg-p->input.config.start_heading_deg));
        /* Station-only 90+90: no yaw blend or STOP at the central handover.
         * Keep the original center waypoint in route.reference for route evidence;
         * compact only collinear timing nodes in this private plan. */
        uint32_t count=0U;
        if(route->qr_edge || fabsf(net-180.0f)>.001f)return 0U;
        parking_entry_input=p->input;
        for(i=0U;i<p->input.count;i++) {
            const FusionPoint next=p->input.points[i];
            while(count>=2U) {
                const FusionPoint a=parking_entry_input.points[count-2U];
                const FusionPoint b=parking_entry_input.points[count-1U];
                const FusionPoint u=delta(a,b),v=delta(b,next);
                if(u.x_mm*v.x_mm+u.y_mm*v.y_mm<=0.0f ||
                   fabsf(u.x_mm*v.y_mm-u.y_mm*v.x_mm)>.000001f*norm(u)*norm(v))break;
                count--;
            }
            parking_entry_input.points[count++]=next;
        }
        parking_entry_input.count=count;
        for(i=0U;i+1U<count;i++)parking_entry_input.speed_mm_s[i]=p->input.speed_mm_s[0];
        /* An off-center departure joins the centerline orthogonally at the
         * source-side projection. Its actual corner keeps the real stop handshake. */
        stop_node=count>2U?1U:0U;
        if(!FusionReference_Prepare(&parking_entry_plan,&parking_entry_input,&check) ||
           !prepare_with_stop(&parking_entry_plan,r,stop_node,route->visited_mask,0U)) {
            r->section_count=0U;return 0U;
        }
        prepared=1U;
    } else if(!storage_approach) {
        if(route->corner_mask && !route->qr_edge &&
           fabsf(fabsf(wraps_deg(p->input.config.goal_heading_deg-p->input.config.start_heading_deg))-180.0f)<.001f)
            prepared=prepare_split_route(&p->input,r,route,stop_node);
        if(!prepared && route->corner_mask && !route->qr_edge) for(i=1U;i+1U<p->input.count;i++) {
            if(!(route->corner_mask&(1UL<<i)))continue;
            if(FusionReference_PrepareHeadingAtNode(&parking_entry_plan,&p->input,i,&check) &&
               prepare_with_stop(&parking_entry_plan,r,stop_node,route->visited_mask,qr_node) &&
               clear_turn_tail(&parking_entry_plan.input,r)) {
                prepared=1U;
                break;
            }
        }
    }
    if(!prepared) {
        r->section_count=0U;
        if(p->heading_node || p->heading_node2) {
            if(!FusionReference_Prepare(&parking_entry_plan,&p->input,&check)) return 0U;
            fallback=&parking_entry_plan;
        }
        if(!prepare_with_stop(fallback,r,stop_node,route->visited_mask,qr_node)) {
            if(!qr_node || qr_node+1U>=p->input.count ||
               !prepare_with_stop(fallback,r,qr_node,route->visited_mask,0U)) return 0U;
            route->qr_stop=1U;
        }
    }
    /* Source turns and coarse departure turns finish before translation. */
    if(!storage_approach && !route->centerline_heading_split &&
       !FusionReference_SourceDirect(&p->input))
        certify_turn_exits(&p->input,r);
    if(!route->entry_needed)return 1U;
    parking_entry_input=p->input;parking_entry_input.count=2U;
    parking_entry_input.points[0]=route->entry_from;parking_entry_input.points[1]=route->entry_to;
    parking_entry_input.config.goal_heading_deg=parking_entry_input.config.start_heading_deg;
    parking_entry_input.speed_mm_s[0]=p->input.speed_mm_s[0];
    if(!FusionReference_Prepare(&parking_entry_plan,&parking_entry_input,&check) ||
       !Zone2MotionReference_Prepare(&parking_entry_plan,&parking_entry_reference))return 0U;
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
    return 1U;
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
    if(!clear_hull(&p->input,&position,1U,body_extent(&envelope,target+0.5f*(lower+upper)),
                   TRACK_MM+.5f))return 0U;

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
    certify_turn_exits(&p->input,r);
    return 1U;
}
#endif

static float ramp_area(float u)
{
    return u*u*u*(1.0f-.5f*u);
}

static float s_ramp_area(float time,float duration,float from,float to)
{
    const float t=fminf(fmaxf(time,0.0f),duration);
    const float b=fminf(REF_ACCEL/REF_JERK,.5f*duration);
    const float x=fmaxf(0.0f,t-b),y=fmaxf(0.0f,t-(duration-b));
    const float jerk=copysignf(REF_JERK,to-from);
    return from*t+jerk*(t*t*t-x*x*x-y*y*y)/6.0f;
}

static FusionPoint sample_span(const Zone2MotionSpan *span,float t,float *heading)
{
    float end=(float)span->duration_ms*.001f;
    float u=t/end,v=1.0f-u;
    uint32_t i;
    if(span->kind==SPAN_TURN) {
        *heading=span->data.turn.start_rad+span->data.turn.delta_rad*u*u*u*(10.0f+u*(6.0f*u-15.0f));
        return span->data.turn.center;
    }
    if(span->kind==SPAN_BLEND) {
        const float basis[6]={v*v*v*v*v,5.0f*u*v*v*v*v,10.0f*u*u*v*v*v,
            10.0f*u*u*u*v*v,5.0f*u*u*u*u*v,u*u*u*u*u};
        FusionPoint point={0};
        *heading=span->data.blend.start_rad+span->data.blend.delta_rad*u*u*u*(10.0f+u*(6.0f*u-15.0f));
        for(i=0U;i<6U;i++) point=add_scaled(point,span->data.blend.control[i],basis[i]);
        return point;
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
        float s=s_ramp_area(t,rise,entry,cruise)+cruise*fminf(cruise_s,fmaxf(0.0f,t-rise))
            +s_ramp_area(t-rise-cruise_s,fall,cruise,exit);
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

uint32_t Zone2MotionReference_Sample(const Zone2MotionReference *r,uint32_t section,
    int32_t elapsed_ms,FusionMotionVector *pose)
{
    const Zone2MotionSection *s;
    const Zone2MotionSpan *span;
    FusionPoint point;
    uint32_t i,t;
    float heading;
    if(!r || !pose || section>=r->section_count) return 0U;
    s=&r->sections[section];
    t=elapsed_ms<0?0U:(uint32_t)elapsed_ms;
    if(t>s->duration_ms) t=s->duration_ms;
    for(i=0U;i+1U<s->span_count;i++) {
        span=&r->spans[s->first_span+i];
        if(t<span->duration_ms) break;
        t-=span->duration_ms;
    }
    span=&r->spans[s->first_span+i];
    heading=s->hold_rad;
    point=sample_span(span,(float)t*.001f,&heading);
    *pose=(FusionMotionVector){point.x_mm,point.y_mm,heading};
    return 1U;
}
