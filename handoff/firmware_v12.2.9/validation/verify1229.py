from pathlib import Path
import struct,sys,subprocess,tempfile
from elftools.elf.elffile import ELFFile
p=next(Path().glob('3.*'))
u=p/'CHASSIS/USER'
z=(u/'stage3_cycle.inc').read_bytes().decode('latin1')
params=(p/'USER/vehicle_parameters.h').read_text(encoding='utf8')
for file in u.glob('*.inc'):
 import re
 assert not re.search(rb'(?<![\d.])63\.0f\b',file.read_bytes()),file
c='#include <assert.h>\n#include <stdint.h>\n'
names='VEHICLE_STAGE3_STANDALONE_PLACE_PULSES VEHICLE_STAGE3_STORAGE_PLACE_PULSES VEHICLE_STAGE3_PROFILE_PRESET_ENABLE VEHICLE_STAGE3_STACK_HEIGHT_MM SOURCE_LIFT_PULSES_PER_MM S3_TASK_CLAMP_DEG S3_TRAY_CLAMP_DEG VEHICLE_GRIP_CLOSE_DEG SOURCE_PREGRIP_DEG VEHICLE_GRIP_OPEN_DEG STARTUP_GRIPPER_ANGLE_DEG'.split()
for name in names:
 c+=next(l.split('/*')[0] for l in (params+'\n'+z).splitlines() if l.startswith('#define '+name+' '))+'\n'
c+='float g_stage3_target_depth[3]=VEHICLE_STAGE3_STANDALONE_PLACE_PULSES,s3_storage_depth[3]=VEHICLE_STAGE3_STORAGE_PLACE_PULSES;\n'
c+=z[z.index('static float S3_RingDepth'):z.index('static float S3_CarrierPickDepth')]
c+='''int main(void){
assert(S3_TASK_CLAMP_DEG==58 && S3_TRAY_CLAMP_DEG==58 && VEHICLE_GRIP_CLOSE_DEG==58);
assert(SOURCE_PREGRIP_DEG==78 && VEHICLE_GRIP_OPEN_DEG==143 && STARTUP_GRIPPER_ANGLE_DEG==73);
for(int i=0;i<3;i++){assert(S3_PlaceDepth(i,1,0)==S3_PlaceDepth(i,0,1));assert(S3_PlaceDepth(i,2,1)==S3_PlaceDepth(i,0,1)-24000);}
}'''
with tempfile.TemporaryDirectory() as d:
 f=Path(d)/'depth.c';f.write_text(c);exe=f.with_suffix('.exe')
 subprocess.run(['gcc',str(f),'-o',str(exe)],check=True);subprocess.run([str(exe)],check=True)
print('PASS actual C depth functions and grip settings')
with open(p/'Objects/Vehicle_Integrated/vehicle_arm.o','rb') as f:
 e=ELFFile(f)
 for name,want in [('g_stage3_target_depth',(64500.019,65495.0156,65375.0156)),('g_stage3_recovery_depth',(64000,)*3)]:
  s=e.get_section_by_name('.symtab').get_symbol_by_name(name)[0];section=e.get_section(s['st_shndx'])
  off=s['st_value']-section['sh_addr'];raw=section.data()[off:off+12]
  assert raw==struct.pack('<3f',*want),name
  print('PASS Keil vehicle_arm.o',name,struct.unpack('<3f',raw))
assert Path('Vehicle_Integrated-v12.2.9.bin').read_bytes().count(struct.pack('<3f',64500.019,65495.0156,65375.0156))==2
exec(Path('validation/vision.py').read_text(encoding='utf8').split('for f in files:')[0])
blank=np.zeros((1080,1920,3),np.uint8)
for color,bands in servo.colors.items():
 rec={};material(blank,servo.colors,[1,color,2],refs['4'],record=rec)
 assert rec['stack_hsv']==[[x['lower'],x['upper']] for x in bands]
print('PASS original HSV ranges',list(servo.colors))
n=0
for f in files:
 servo.reset();im=cv2.imread(f);a=step(im);d=np.asarray(refs['3']['target'])-a['v9_center']
 if np.linalg.norm(d)>140:step(shift(im,np.rint(d/2)))
 moved=shift(im,np.rint(d));b=step(moved);c=step(moved)
 assert b['ring_phase']==1 and b['pixel_in_window'] and c['ring_phase']==2
 n+=int(bool(c['v9_status']))
 print('light blue',f,c['v9_reason'],c.get('top_candidates'))
print('light blue translated top accepted',n,'of',len(files))
roi=cv2.imread('validation/green-9622.png');blank[420:678,855:1113]=roi
rec={};result=material(blank,servo.colors,[3,4,2],refs['4'],record=rec)
print('green 9622 accepted',result is not None,rec)
