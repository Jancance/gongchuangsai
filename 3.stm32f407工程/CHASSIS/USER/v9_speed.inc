/* O91: run pose seq status mode age ex ey yaw vx vy w cx cy use_hwt.
   Pixel errors are milli-px, angles milli-deg, speeds milli-mm/s and milli-deg/s. */
static void V9_Line(uint32_t now){
 uint32_t f[15],i,n,crc=0;
 V9Speed s={0};
 AppZone2Station st;
 if(s3_used<10||!s3_module_run||g_stage3_state!=2U)return;
 n=s3_used-4;
 if(SC_ReadFields(s3_input+4,s3_input+n,0x3fc0U,f,15U)!=15U)return;
 for(i=n;i<s3_used;i++){
  char h=s3_input[i];
  if(h>='0'&&h<='9')crc=crc*16+h-'0';
  else if(h>='A'&&h<='F')crc=crc*16+h-'A'+10;else return;
 }
 if(crc!=SC_Crc(s3_input,n)){g_stage3_rx_bad++;return;}
 if(!AppZone2_StationRead(&st)||st.ticket!=s3_module_run||f[4]!=st.kind||
    f[0]!=g_stage3_run||f[1]!=g_stage3_pose){
    v9_cancel=1;s3_valid=0;return;
 }
 if(!f[2]||(s3_seq&&(int32_t)(f[2]-s3_seq)<=0))return;
 s.run=f[0];s.pose=f[1];s.seq=f[2];s.mode=f[4];s.stamp=now-f[5];
 s.ex=(int32_t)f[6];s.ey=(int32_t)f[7];s.yaw=(int32_t)f[8];
 s.vx=(int32_t)f[9];s.vy=(int32_t)f[10];s.w=(int32_t)f[11];
 s.cx=(int32_t)f[12];s.cy=(int32_t)f[13];s.hwt=f[14];
 s.valid=f[3];s.lock=f[3]==1U;
 if(f[3]>2U||f[5]>(s.mode==4?500U:160U)||s.hwt>1U||(s.hwt&&s.mode!=4)||
    hypotf((float)s.vx,(float)s.vy)>55001.0f||fabsf((float)s.w)>8000.0f||
    (s.lock&&(fabsf((float)s.ex)>2000||fabsf((float)s.ey)>2000||
    fabsf((float)s.yaw)>1000||s.vx||s.vy||s.w)))s.valid=s.lock=0;
 s3_seq=s.seq;s3_rx_tick=now;s3_age=f[5];s3_valid=s.valid;
 taskENTER_CRITICAL();
 v9_observation=s;v9_cancel=!s.valid;
 taskEXIT_CRITICAL();
 g_stage3_rx++;g_stage3_error_yaw_mdeg=s.yaw;
 g_stage3_vision_quality_present=1;g_stage3_vision_reason=!s.valid;
}
