#include "source_parallel_flow.h"
#include <string.h>
static uint32_t pose_valid(const SPF_Pose *p)
{return p && p->dm_deg>=0 && p->dm_deg<=270 && p->extension_mm>=0 &&
 p->extension_mm<=170 && p->lift_pulses>=0 && p->lift_pulses<=SPF_MAX_LIFT_PULSES;}
static uint32_t pose_valid_limit(const SPF_Pose *p,uint32_t limit)
{return p && p->dm_deg>=0 && p->dm_deg<=270 && p->extension_mm>=0 &&
 p->extension_mm<=170 && p->lift_pulses>=0 && p->lift_pulses<=limit;}
static uint32_t due(uint32_t now,uint32_t deadline)
{return (int32_t)(now-deadline)>=0;}
static void stage(SPF_Flow *f,uint32_t state,uint32_t now)
{f->state=state;f->issued=0;f->last_progress_ms=now;}
uint32_t SPF_Begin(SPF_Flow *f,const SPF_Config *cfg,uint32_t now)
{
 if(!f || !cfg || (f->state!=SPF_IDLE && f->state!=SPF_DONE) ||
  !cfg->run_id || !cfg->pose_version || cfg->live_references_valid!=1 ||
  cfg->deploy_sweep_valid!=1 || !pose_valid(&cfg->deploy) ||
  cfg->gripper_open_deg<0 || !(cfg->gripper_open_deg<=180.0f) ||
  cfg->transaction_timeout_ms<1000 || cfg->transaction_timeout_ms>15000)return 0;
 memset(f,0,sizeof(*f));f->config=*cfg;stage(f,SPF_DEPLOY,now);return 1;
}
void SPF_Cancel(SPF_Flow *f,uint32_t reason)
{if(f && f->state!=SPF_FAULT){f->fault=reason?reason:1;f->state=SPF_FAULT;f->stop_pending=1;f->issued=0;}}
static void command_base(SPF_Flow *f,SPF_Command *c)
{
 memset(c,0,sizeof(*c));c->run_id=f->config.run_id;c->pose_version=f->config.pose_version;
 c->sequence=++f->sequence;c->item=f->item;c->dm_deg_s=SPF_DM_DEG_S;
 c->station_extension_profile=f->state!=SPF_ROUTE_AND_STOW;
 c->extension_rpm=SPF_EXT_RPM;c->lift_rpm=VEHICLE_SOURCE_LIFT_RPM;
 c->stepper_accel_rpm_s=SPF_STEPPER_ACCEL;c->keep_vm_on=1;
}
uint32_t SPF_ReadCommand(SPF_Flow *f,SPF_Command *out,uint32_t now)
{
 SPF_Command c;if(!f || !out || f->issued)return 0;
 if(f->state==SPF_IDLE || f->state==SPF_DONE || f->state==SPF_WAIT_TARGET)return 0;
 if(f->state==SPF_FAULT && !f->stop_pending)return 0;
 command_base(f,&c);
 switch(f->state){
 case SPF_DEPLOY:c.kind=SPF_CMD_DEPLOY;c.axes_mask=SPF_DM|SPF_EXT;
  c.goal=f->config.deploy;c.gripper_deg=f->config.gripper_open_deg;break;
 case SPF_ALIGN:c.kind=SPF_CMD_ALIGN;break; /* A fit and real body correction */
 case SPF_PICK:c.kind=SPF_CMD_PICK;c.axes_mask=SPF_DM|SPF_EXT|SPF_LIFT;c.goal=f->command.goal;break;
 case SPF_CLOSE:c.kind=SPF_CMD_CLOSE;c.gripper_deg=f->config.gripper_close_deg;break;
 case SPF_TRANSFER:c.kind=SPF_CMD_TRANSFER;c.axes_mask=7;c.goal=f->config.transfer;break;
 case SPF_PLACE:c.kind=SPF_CMD_PLACE;c.axes_mask=7;c.goal=f->config.place;break;
 case SPF_RELEASE:c.kind=SPF_CMD_RELEASE;c.gripper_deg=f->config.gripper_open_deg;break;
 case SPF_NEXT:c.kind=SPF_CMD_NEXT;c.axes_mask=7;c.goal=f->config.deploy;break;
 case SPF_ROUTE_AND_STOW:c.kind=SPF_CMD_ROUTE_AND_STOW;c.axes_mask=7|SPF_ROUTE|SPF_STOW;
  c.goal=f->config.initial;c.gripper_deg=f->config.initial_gripper_deg;
  c.route_stage=3;c.return_to_top_after_all_three=1;break;
 default:c.kind=SPF_CMD_STOP;c.axes_mask=7|SPF_ROUTE|SPF_STOW;break;
 }
 f->command=c;f->issued=1;f->last_progress_ms=now;*out=c;return 1;
}
uint32_t SPF_Report(SPF_Flow *f,uint32_t sequence,uint32_t success,uint32_t mask,uint32_t now)
{
 if(!f || !f->issued || sequence!=f->command.sequence)return 0;
 if(!success){SPF_Cancel(f,2);return 1;}
 if(f->state==SPF_FAULT){f->stop_pending=0;return 1;}
 switch(f->state){
 case SPF_DEPLOY:stage(f,SPF_ALIGN,now);break;
 case SPF_ALIGN:stage(f,SPF_WAIT_TARGET,now);break;
 case SPF_PICK:stage(f,SPF_CLOSE,now);break;
 case SPF_CLOSE:stage(f,SPF_TRANSFER,now);break;
 case SPF_TRANSFER:stage(f,SPF_PLACE,now);break;
 case SPF_PLACE:stage(f,SPF_RELEASE,now);break;
 case SPF_RELEASE:
  /* This report means backend-confirmed placed-and-release completion,
   * never mere command ACK. Each item is counted once. */
  f->placed++;if(f->placed==3){f->branch_done_mask=0;stage(f,SPF_ROUTE_AND_STOW,now);}
  else {f->item++;stage(f,SPF_NEXT,now);}break;
 case SPF_NEXT:stage(f,SPF_WAIT_TARGET,now);break;
 case SPF_ROUTE_AND_STOW:
  if(mask&~(SPF_ROUTE|SPF_STOW))return 0;
  f->branch_done_mask|=mask;
  if(f->branch_done_mask==(SPF_ROUTE|SPF_STOW))stage(f,SPF_DONE,now);
  break;
 default:return 0;
 }return 1;
}
uint32_t SPF_TargetReady(SPF_Flow *f,const SPF_Target *t,uint32_t now)
{
 uint32_t i;
 if(!f || !t || f->state!=SPF_WAIT_TARGET || !f->config.carrier_height_valid ||
  !f->config.transfer_sweep_valid || !f->config.stow_while_driving_valid ||
  !pose_valid(&f->config.transfer) || !pose_valid(&f->config.place) || !pose_valid(&f->config.initial) ||
  !(f->config.gripper_close_deg>=0 && f->config.gripper_close_deg<=180.0f) ||
  !(f->config.initial_gripper_deg>=0 && f->config.initial_gripper_deg<=180.0f) ||
  t->run_id!=f->config.run_id || t->pose_version!=f->config.pose_version ||
  t->sequence<=f->last_target_sequence || !t->color_id || t->color_id>6 ||
  f->item>=3 || t->color_id!=f->config.requested_colors[f->item] || !t->instance_id ||
  t->stationary!=1 || t->sweep_valid!=1 || !pose_valid(&t->pick) ||
  (int32_t)(now-t->observed_ms)<0 || now-t->observed_ms>150 ||
  due(now,t->usable_until_ms) || !t->safe_exit_budget_ms ||
  t->usable_until_ms-now<t->safe_exit_budget_ms)return 0;
 for(i=0;i<f->item;i++)if(f->used_instances[i]==t->instance_id)return 0;
 f->used_instances[f->item]=t->instance_id;
 f->last_target_sequence=t->sequence;f->last_color=t->color_id;
 f->command.goal=t->pick;stage(f,SPF_PICK,now);return 1;
}
void SPF_Service(SPF_Flow *f,uint32_t now)
{
 /* v1.12.3: no business transaction deadline; faults/cancel and axis checks remain. */
 (void)f;(void)now;
}
uint32_t SPF_GroupBegin(SPF_Group *g,const SPF_Command *c,const SPF_GroupIO *io,
 uint32_t verified,uint32_t skew,uint32_t timeout)
{
 if(!g || !c || !io || (g->state && g->state!=3) || verified!=1 ||
  !io->prepare || !io->start || !io->poll || !io->stop || !io->clock_ms ||
  !(c->axes_mask&7) || (c->axes_mask&~7U) ||
  (c->source_extension_position_only && (c->source_extension_position_only!=1U ||
   !(c->axes_mask&SPF_EXT) || c->lift_limit_pulses ||
   (c->kind!=SPF_CMD_PICK && c->kind!=SPF_CMD_TRANSFER))) ||
  c->carrier_yaw_arrival>1U || c->storage_return>1U || c->yaw_after_lift_rise>1U ||
  (c->return_yaw_rise_divisor && ((c->return_yaw_rise_divisor>3U) ||
   (c->return_yaw_rise_divisor==1U && c->kind!=SPF_CMD_STAGE3_EMPTY_HANDOFF) ||
   (c->return_yaw_rise_divisor==2U && c->kind!=SPF_CMD_STAGE3_STORAGE_EXIT) ||
   c->lift_limit_pulses!=SPF_STAGE3_MAX_LIFT_PULSES ||
   !(c->axes_mask&SPF_LIFT) || !(c->axes_mask&SPF_DM) ||
   c->goal.extension_mm!=0.0f ||
   (c->kind!=SPF_CMD_STAGE3_FAST_TRANSFER && c->kind!=SPF_CMD_STAGE3_EMPTY_HANDOFF &&
    c->kind!=SPF_CMD_STAGE3_STORAGE_EXIT && c->kind!=SPF_CMD_STAGE3_LOADED_RETURN))) ||
  (c->yaw_after_lift_rise && c->kind!=SPF_CMD_STAGE3_EMPTY_HANDOFF &&
   c->kind!=SPF_CMD_STAGE3_STORAGE_EXIT) ||
  (c->carrier_yaw_arrival && (c->storage_return || !(c->axes_mask&SPF_DM))) ||
  (c->storage_return && c->kind!=SPF_CMD_STAGE3_STORAGE_EXIT) ||
  (c->lift_limit_pulses && c->lift_limit_pulses!=SPF_STAGE3_MAX_LIFT_PULSES) ||
  !pose_valid_limit(&c->goal,c->lift_limit_pulses?c->lift_limit_pulses:SPF_MAX_LIFT_PULSES) ||
  (c->dm_deg_s!=SPF_DM_DEG_S &&
   !(c->kind==SPF_CMD_STAGE3_STORAGE_EXIT && c->dm_deg_s==SPF_STORAGE_RETURN_DM_DEG_S) &&
   !(c->kind==SPF_CMD_TRANSFER && c->axes_mask==SPF_DM &&
     c->lift_limit_pulses==SPF_STAGE3_MAX_LIFT_PULSES && c->dm_deg_s==SPF_STAGE3_DM_DEG_S)) ||
  c->extension_rpm!=(c->kind==SPF_CMD_SOURCE_OBSERVE_PREP?
     VEHICLE_SOURCE_OBSERVE_EXTENSION_RPM:SPF_EXT_RPM) ||
  (c->kind==SPF_CMD_SOURCE_OBSERVE_PREP &&
   (c->axes_mask!=(SPF_DM|SPF_EXT) || c->lift_limit_pulses!=0U ||
    c->goal.dm_deg!=180.0f || c->goal.extension_mm!=65.0f || c->goal.lift_pulses!=0.0f)) ||
  (c->kind==SPF_CMD_STAGE3_FAST_TRANSFER &&
   (c->lift_limit_pulses!=SPF_STAGE3_MAX_LIFT_PULSES ||
    (c->axes_mask!=(SPF_EXT|SPF_LIFT) &&
     !(c->axes_mask==SPF_LIFT && c->goal.extension_mm==0.0f) &&
     !(c->axes_mask==(SPF_DM|SPF_EXT) && c->goal.lift_pulses==0.0f)))) ||
  (c->kind==SPF_CMD_STAGE3_CARRY_PLACE &&
   (c->axes_mask!=(SPF_EXT|SPF_LIFT) || c->lift_limit_pulses!=SPF_STAGE3_MAX_LIFT_PULSES)) ||
  ((c->kind==SPF_CMD_STAGE3_LOADED_RETURN || c->kind==SPF_CMD_STAGE3_EMPTY_HANDOFF ||
    c->kind==SPF_CMD_STAGE3_CARRY_RISE || c->kind==SPF_CMD_STAGE3_STORAGE_EXIT) &&
   (c->axes_mask!=(c->kind==SPF_CMD_STAGE3_EMPTY_HANDOFF && !c->yaw_after_lift_rise?
                   (SPF_DM|SPF_LIFT):(SPF_DM|SPF_EXT|SPF_LIFT)) ||
    c->goal.extension_mm!=0.0f || c->lift_limit_pulses!=SPF_STAGE3_MAX_LIFT_PULSES)) ||
  (c->kind==SPF_CMD_SOURCE_EMPTY_OBSERVE_RETURN &&
   (c->axes_mask!=SPF_LIFT || c->lift_limit_pulses!=0U ||
    c->goal.lift_pulses!=600.0f || c->goal.dm_deg!=0.0f ||
    c->goal.extension_mm!=0.0f)) ||
  (c->kind==SPF_CMD_CARRIER_LOWER &&
   (c->axes_mask!=SPF_LIFT || c->goal.extension_mm!=0.0f ||
    (!c->lift_limit_pulses && (c->goal.dm_deg!=36.5f || c->goal.lift_pulses!=5800.0f)) ||
    (c->lift_limit_pulses && c->goal.lift_pulses<(float)SPF_CARRIER_EXTRA_DOWN_PULSES))) ||
  (c->kind==SPF_CMD_STAGE3_TOUCHDOWN && (c->axes_mask!=SPF_LIFT ||
   c->lift_limit_pulses!=SPF_STAGE3_MAX_LIFT_PULSES || !(c->goal.lift_pulses>=3200.0f))) ||
  c->lift_rpm!=(c->kind==SPF_CMD_STAGE3_TOUCHDOWN?SPF_STAGE3_TOUCHDOWN_RPM:
   (c->kind==SPF_CMD_STAGE3_CARRY_RISE?SPF_STAGE3_CARRY_RISE_LIFT_RPM:
    (c->kind==SPF_CMD_SOURCE_EMPTY_OBSERVE_RETURN?SPF_SOURCE_EMPTY_OBSERVE_RETURN_LIFT_RPM:
     (c->kind==SPF_CMD_CARRIER_LOWER?SPF_CARRIER_LOWER_LIFT_RPM:
      (c->lift_limit_pulses?SPF_LIFT_RPM:VEHICLE_SOURCE_LIFT_RPM))))) ||
  c->stepper_accel_rpm_s!=(c->kind==SPF_CMD_SOURCE_OBSERVE_PREP?
     VEHICLE_SOURCE_OBSERVE_EXTENSION_ACCEL:SPF_STEPPER_ACCEL) ||
  !c->keep_vm_on || skew<1 || skew>100 || (timeout && timeout<100) || timeout>15000)return 0;
 memset(g,0,sizeof(*g));g->command=*c;g->io=*io;g->max_start_skew_ms=skew;
 if(c->return_yaw_rise_divisor){
  g->delayed_mask=SPF_DM;g->release_mask=c->axes_mask&~SPF_DM;
 }else if(c->kind==SPF_CMD_STAGE3_LOADED_RETURN || c->kind==SPF_CMD_STAGE3_CARRY_RISE ||
    c->kind==SPF_CMD_STAGE3_STORAGE_EXIT){
  g->delayed_mask=SPF_DM;g->release_mask=SPF_EXT|SPF_LIFT;
 }else if(c->kind==SPF_CMD_STAGE3_EMPTY_HANDOFF){
  g->delayed_mask=SPF_DM;g->release_mask=SPF_LIFT;
 }
 g->timeout_ms=timeout;g->progress_ms=g->begin_ms=io->clock_ms(io->context);g->state=1;return 1;
}
void SPF_GroupCancel(SPF_Group *g,uint32_t reason)
{
 if(g && g->state!=4){g->state=4;g->fault=reason?reason:1;
  /* Even prepare may enable/queue an axis; cancel all owned axes. */
  g->stop_mask=g->command.axes_mask&7;}
}
void SPF_GroupService(SPF_Group *g)
{
 uint32_t bit,result,now,initial_mask;if(!g || !g->state || g->state==3)return;
 if(g->state==4){
  for(bit=1;bit<=4;bit<<=1)if((g->stop_mask&bit) && g->io.stop(g->io.context,bit))g->stop_mask&=~bit;
  return;
 }
 now=g->io.clock_ms(g->io.context);
 if(g->timeout_ms && now-g->progress_ms>=g->timeout_ms){SPF_GroupCancel(g,3);return;}

 if(g->delayed_mask &&
    !((g->command.kind==SPF_CMD_STAGE3_LOADED_RETURN ||
       g->command.kind==SPF_CMD_STAGE3_EMPTY_HANDOFF ||
       g->command.kind==SPF_CMD_STAGE3_CARRY_RISE || g->command.kind==SPF_CMD_STAGE3_STORAGE_EXIT ||
       g->command.return_yaw_rise_divisor) && g->state==1U)){
  /* Prepare only released axes: preparing DM can queue a retarget. */
  for(bit=1U;bit<=4U;bit<<=1)if((g->command.axes_mask&bit) && !(g->started&bit) &&
     (g->release_mask&bit)){
   if(!(g->prepared&bit)){
    result=g->io.prepare(g->io.context,bit,&g->command);
    if(result==2U){SPF_GroupCancel(g,4U);return;}
    if(result==1U){g->prepared|=bit;g->progress_ms=now;}
    break;
   }
    if(!g->started)g->first_start_ms=now;
    g->started|=bit;g->progress_ms=now;
    if(g->io.start(g->io.context,bit,&g->command)!=1U){SPF_GroupCancel(g,6U);return;}
    g->last_start_ms=g->io.clock_ms(g->io.context);
   g->state=2U;break;
  }
  /* Keep servicing moving axes while a later release waits for height. */
  for(bit=1U;bit<=4U;bit<<=1)if((g->started&bit) && !(g->done&bit)){
   result=g->io.poll(g->io.context,bit);
   if(result==2U){SPF_GroupCancel(g,7U);return;}
   if(result==1U){g->done|=bit;g->progress_ms=now;}
  }
  if(g->done==g->command.axes_mask)g->state=3U;
  return;
 }
 if(g->state==1){
  /* 回收组先准备并缓存两轴，再广播启动；旋转轴仍归同一组所有。 */
  initial_mask=g->command.axes_mask;
  if(g->command.kind==SPF_CMD_STAGE3_LOADED_RETURN ||
     g->command.kind==SPF_CMD_STAGE3_EMPTY_HANDOFF ||
     g->command.kind==SPF_CMD_STAGE3_CARRY_RISE ||
     g->command.kind==SPF_CMD_STAGE3_STORAGE_EXIT || g->command.return_yaw_rise_divisor)initial_mask&=~g->delayed_mask;
  for(bit=1;bit<=4;bit<<=1)if((initial_mask&bit) && !(g->prepared&bit)){
   result=g->io.prepare(g->io.context,bit,&g->command);
   if(result==2){SPF_GroupCancel(g,4);return;}
   if(result==1){g->prepared|=bit;g->progress_ms=g->io.clock_ms(g->io.context);}
   else return;
  }
  if((g->prepared&initial_mask)!=initial_mask)return;
  /* No completion wait between starts: every prepared axis is released
   * in one owner service. Cross-bus physical simultaneity is not claimed. */
  for(bit=1;bit<=4;bit<<=1)if(initial_mask&bit){
   now=g->io.clock_ms(g->io.context);if(!g->started)g->first_start_ms=now;
   /* Start skew is diagnostic only; the group deadline still applies. */
   g->started|=bit;g->progress_ms=now; /* uncertain start failure still needs STOP */
   if(g->io.start(g->io.context,bit,&g->command)!=1){SPF_GroupCancel(g,6);return;}
   g->last_start_ms=g->io.clock_ms(g->io.context);
   /* Measured start skew retained in first/last_start_ms. */
  }
  g->state=2;return;
 }
 for(bit=1;bit<=4;bit<<=1)if((g->command.axes_mask&bit) && !(g->done&bit)){
  result=g->io.poll(g->io.context,bit);
  if(result==2){SPF_GroupCancel(g,7);return;}
  if(result==1){g->done|=bit;g->progress_ms=now;}
 }
 if(g->done==g->command.axes_mask)g->state=3;
}
