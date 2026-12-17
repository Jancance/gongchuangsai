/* Stack OX2: 1 = ground row, 2 = middle material top. */
static void V9_PixelLine(uint32_t now){
 uint32_t f[14]={0},i,n,crc=0;
 uint32_t ring=!strncmp(s3_input,"OX2,",4),count=ring?14U:12U;
 V9Speed s={0};
 AppZone2Station st;
 if(s3_used<10||!s3_module_run||g_stage3_state!=2U)return;
 n=s3_used-4;
 if(SC_ReadFields(s3_input+4,s3_input+n,1UL<<13,f,count)!=count)return;
 for(i=n;i<s3_used;i++){
  char h=s3_input[i];
  if(h>='0'&&h<='9')crc=crc*16+h-'0';
  else if(h>='A'&&h<='F')crc=crc*16+h-'A'+10;else return;
 }
 if(crc!=SC_Crc(s3_input,n)){g_stage3_rx_bad++;return;}
 if(!AppZone2_StationRead(&st)||st.ticket!=s3_module_run||f[10]!=st.kind||
    f[0]!=g_stage3_run||f[1]!=g_stage3_pose){
    v9_cancel=1;s3_valid=0;return;
 }
 if(!ring || (st.kind!=2U && st.kind!=3U && st.kind!=4U) ||
    (st.kind==4U && !f[12]) ||
    f[12]>2U || (int32_t)f[13]<-90000 || (int32_t)f[13]>90000)return;
 if(!f[2]||(s3_seq&&(int32_t)(f[2]-s3_seq)<=0))return;
 if(!Pixel_Decode(&s,f,now,st.kind,ring?f[12]:0U)){g_stage3_rx_bad++;return;}
 if(ring){
  s.yaw=(int32_t)f[13];
  if(V9_RingObserve(&s,s.stage,now)){
   /* Lost the preceding row message: request full-field reacquisition. */
   Pixel_Publish(s,now);S3_Pose();return;
  }
 }
 s3_seq=s.seq;s3_rx_tick=now;s3_age=f[11];s3_valid=s.valid;
 Pixel_Publish(s,now);
 g_stage3_rx++;g_stage3_error_yaw_mdeg=s.yaw;
 g_stage3_vision_quality_present=1;g_stage3_vision_reason=!s.valid;
}

