from pathlib import Path
import hashlib,json,shutil
root=Path(__file__).resolve().parents[2]
out=Path(__file__).resolve().parent
files=['CHASSIS/USER/vehicle_tuning.h','CHASSIS/USER/zone2_nav_path.h','CHASSIS/USER/zone2_nav_path.c','CHASSIS/USER/stage3_cycle.inc','CHASSIS/USER/integration10_complete.inc']
manifest={}
def edit(name,replacements):
 p=root/name; data=p.read_bytes(); before=data
 for old,new in replacements:
  old=old.replace('\n','\r\n').encode('ascii'); new=new.replace('\n','\r\n').encode('ascii')
  assert data.count(old)==1,(name,old,data.count(old))
  data=data.replace(old,new)
 backup=out/'before'/name; backup.parent.mkdir(parents=True,exist_ok=True); backup.write_bytes(before)
 p.write_bytes(data)
 manifest[name]={'before':hashlib.sha256(before).hexdigest(),'after':hashlib.sha256(data).hexdigest(),'crlf_before':before.count(b'\r\n'),'crlf_after':data.count(b'\r\n'),'bare_lf_before':before.count(b'\n')-before.count(b'\r\n'),'bare_lf_after':data.count(b'\n')-data.count(b'\r\n')}
edit(files[0],[('#define VEHICLE_STAGE1_FORWARD_CM 15.0f\n#define FIELD_SCAN_X_MM ((FIELD_START1_X_MM+FIELD_START2_X_MM)*0.5f)\n#define FIELD_SCAN_Y_MM (FIELD_START1_Y_MM+VEHICLE_STAGE1_FORWARD_CM*10.0f)',
'#define FIELD_SCAN_X_MM 1200.0f\n#define FIELD_SCAN_Y_MM 350.0f\n#define VEHICLE_STAGE1_FORWARD_CM ((FIELD_SCAN_Y_MM-FIELD_START1_Y_MM)/10.0f)')])
edit(files[1],[('#include "app_config.h"','#include "app_config.h"\n#include "vehicle_tuning.h"'),('#define ZONE2_QR_Y_MM 300.0f','#define ZONE2_QR_Y_MM FIELD_SCAN_Y_MM')])
edit(files[2],[('    const uint32_t blocked=map->occupied_mask&(1UL<<ZONE2_QR_BLOCKED_CELL);\n    const FusionPoint scan={FIELD_SCAN_X_MM,blocked?FIELD_SCAN_Y_MM:ZONE2_QR_Y_MM};','    const FusionPoint scan={FIELD_SCAN_X_MM,FIELD_SCAN_Y_MM};')])
edit(files[3],[('static float s3_pick,s3_carrier,s3_yaw[3],s3_x[3],s3_depth[3];','static float s3_pick,s3_carrier,s3_yaw[3],s3_x[3],s3_depth[3];\nstatic float s3_place_yaw[3],s3_place_x[3];'),
('static float S3_RingDepth(uint32_t ring,uint32_t storage)',
'/* Placement only: ring index 1 is physical ring 2, independent of item order.\n * Old ruler radius candidate 255-94=161mm; left5/up10 => +5.300932mm/-3.447387deg.\n * Keep the taught rough/storage yaw difference and all recovery coordinates. */\nstatic void S3_PlaceTarget(uint32_t ring,uint32_t storage,float *yaw,float *x)\n{\n *yaw=S3_RingYaw(ring,storage);*x=g_stage3_target_x[ring];\n if(s3_module_run && g_stage3_cycle_mode!=2U && ring==1U){\n  *yaw-=3.4473869f;*x+=5.3009320f;\n }\n}\nstatic float S3_RingDepth(uint32_t ring,uint32_t storage)'),
('  const float depth=S3_PlaceDepth(j,g_stage3_cycle_mode,storage);','  float place_yaw,place_x;\n  S3_PlaceTarget(j,storage,&place_yaw,&place_x);\n  if(!(place_yaw>=0.0f && place_yaw<=270.0f) ||\n     !(place_x>=0.0f && place_x<=170.0f))return 0U;\n  const float depth=S3_PlaceDepth(j,g_stage3_cycle_mode,storage);'),
('  s3_yaw[i]=S3_RingYaw(i,storage);s3_x[i]=g_stage3_target_x[i];','  s3_yaw[i]=S3_RingYaw(i,storage);s3_x[i]=g_stage3_target_x[i];\n  S3_PlaceTarget(i,storage,&s3_place_yaw[i],&s3_place_x[i]);'),
('g_it_axes=SPF_DM|SPF_EXT|SPF_LIFT;g_it_dm_deg=s3_yaw[target];','g_it_axes=SPF_DM|SPF_EXT|SPF_LIFT;g_it_dm_deg=s3_place_yaw[target];'),
('   S3_Axis(SPF_DM,s3_yaw[target]);break;\n  case S3_SYNC_PLACE_PHASE:','   S3_Axis(SPF_DM,s3_place_yaw[target]);break;\n  case S3_SYNC_PLACE_PHASE:'),
('    g_it_extension_mm=s3_x[target];\n    g_it_lift_pulses=s3_depth[target];','    g_it_extension_mm=s3_place_x[target];\n    g_it_lift_pulses=s3_depth[target];'),
('   }else S3_Axis(SPF_EXT,s3_x[target]);','   }else S3_Axis(SPF_EXT,s3_place_x[target]);')])
edit(files[4],[('g_it_extension_mm!=0.0f || g_it_dm_deg!=s3_yaw[s3_positions[g_stage3_item]-1U] ||','g_it_extension_mm!=0.0f || g_it_dm_deg!=s3_place_yaw[s3_positions[g_stage3_item]-1U] ||'),
('it_stage3_place.goal.extension_mm=s3_x[ring];','it_stage3_place.goal.extension_mm=s3_place_x[ring];')])
# Preserve the pre-existing project edits, recorded without modifying the project file.
project=root/'gongxun-f407.uvprojx'
shutil.copyfile(project,out/'before/gongxun-f407.uvprojx')
manifest['gongxun-f407.uvprojx']={'preserved':hashlib.sha256(project.read_bytes()).hexdigest()}
(out/'source_manifest.json').write_text(json.dumps(manifest,indent=2),encoding='utf-8')
print(json.dumps(manifest,indent=2))
