/* O3T,run,sequence,command,ring,issued_mcu_ms,CRC. Never queued. */
static uint32_t RoughWireLine(uint32_t now)
{
 uint32_t f[5],n,i,crc=0U;
 if(strncmp(s3_input,"O3T,",4U))return 0U;
#if !APP_MOTOR_OFFLINE_ONLY
 n=s3_used>=8U?s3_used-4U:0U;
 if(!n || SC_ReadFields(s3_input+4,s3_input+n,0U,f,5U)!=5U)return 1U;
 for(i=n;i<s3_used;i++){
  char h=s3_input[i];
  if(h>='0' && h<='9')crc=crc*16U+(uint32_t)(h-'0');
  else if(h>='A' && h<='F')crc=crc*16U+(uint32_t)(h-'A'+10);
  else return 1U;
 }
 if(crc!=SC_Crc(s3_input,n) || f[0]!=g_stage3_run || !f[0])return 1U;
 if(f[2]==8U){rough_export=1U;return 1U;} /* Read-only, repeatable export. */
 if(!f[1] || (int32_t)(f[1]-g_rough_command_sequence)<=0 || g_rough_request ||
    !f[4] || (int32_t)(now-f[4])<0 || now-f[4]>1000U ||
    (f[2]!=1U && f[2]!=2U && f[2]!=3U && f[2]!=4U && f[2]!=9U) ||
    (f[2]==1U && g_rough_state!=1U) || (f[2]==2U && g_rough_state!=3U) ||
    (f[2]==3U && g_rough_state!=5U) || (f[2]==4U && g_rough_state!=8U)){
  g_rough_command_rejected++;return 1U;
 }
 rough_cmd_tick=f[4];rough_cmd_run=f[0];rough_cmd_seq=f[1];rough_cmd_ring=f[3];
 g_rough_command_sequence=f[1];g_rough_request=f[2];
#else
 (void)now;(void)f;(void)n;(void)i;(void)crc;
#endif
 return 1U;
}
/* 256-byte UART frame bound; all coordinates retain their declared native units. */
static uint32_t RoughTelemetry(uint32_t now)
{
#if !APP_MOTOR_OFFLINE_ONLY
 char wire[256];int n=0;
 uint32_t row,ring,sample;
 volatile RoughPoint *p;
 volatile TeachAlignment *a=&g_teach_alignment;
 if(!rough_export || now-rough_export_tick<30U)return 0U;
 row=rough_export-1U;
 if(row==0U)n=snprintf(wire,sizeof(wire),"R3S,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,",
  (unsigned long)g_stage3_run,(unsigned long)g_rough_state,(unsigned long)g_rough_fault,
  (unsigned long)g_rough_mask,(unsigned long)g_rough_point_cursor,
  (unsigned long)g_rough_command_sequence,(unsigned long)g_rough_command_rejected,
  (unsigned long)TeachLockResult(s3_module_run),(unsigned long)now);
 else if(row==1U)n=snprintf(wire,sizeof(wire),"R3A,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%ld,%ld,%lu,%lu,",
  (unsigned long)a->valid,(unsigned long)a->run,(unsigned long)a->pose,(unsigned long)a->sequence,
  (unsigned long)a->observed_ms,(unsigned long)a->locked_ms,
  (unsigned long)a->cx,(unsigned long)a->cy,(unsigned long)a->tx,(unsigned long)a->ty,
  (long)a->du,(long)a->dv,(unsigned long)a->calibration,(unsigned long)a->firmware);
 else if(row==2U)n=snprintf(wire,sizeof(wire),"R3H,%lu,%.5f,%.5f,%.5f,%.5f,%.3f,%.3f,%lu,%lu,",
  (unsigned long)a->run,a->target_heading,a->map_heading,a->raw_hwt,a->heading_error,a->map_x,a->map_y,
  (unsigned long)a->hwt_angle_ms,(unsigned long)a->hwt_rate_ms);
 else if(row<12U){
  ring=(row-3U)/3U;sample=(row-3U)%3U;p=&g_rough_samples[ring][sample];
  n=snprintf(wire,sizeof(wire),"R3P,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%.5f,%.5f,%.5f,%.5f,%.3f,",
   (unsigned long)g_stage3_run,(unsigned long)(ring+1U),(unsigned long)(sample+1U),
   (unsigned long)p->tick,(unsigned long)p->dm_raw,(unsigned long)p->dm_tick,
   (unsigned long)(p->x_raw<0?-p->x_raw:p->x_raw),(unsigned long)(p->x_raw<0),
   (unsigned long)(p->z_raw<0?-p->z_raw:p->z_raw),(unsigned long)(p->z_raw<0),
   (unsigned long)p->x_tick,(unsigned long)p->z_tick,
   (unsigned long)p->x_scale,(unsigned long)p->z_scale,
   p->yaw_deg,p->x_deg,p->z_deg,p->x_mm,p->depth);
 }else n=snprintf(wire,sizeof(wire),"R3E,%lu,%lu,",(unsigned long)g_stage3_run,(unsigned long)g_rough_mask);
 if(n<=0 || n>249)return 1U;
 snprintf(wire+n,sizeof(wire)-(uint32_t)n,"%04X\r\n",SC_Crc(wire,(uint32_t)n));
 if(USART6_VisionSend((uint8_t*)wire,(uint16_t)(n+6))){
  rough_export_tick=now;
  rough_export=row>=12U?0U:rough_export+1U;
 }
 return 1U;
#else
 (void)now;return 0U;
#endif
}
