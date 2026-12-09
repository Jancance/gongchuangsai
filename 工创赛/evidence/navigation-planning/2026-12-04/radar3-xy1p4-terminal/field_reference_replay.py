import json
import struct
import sys
from pathlib import Path

root=Path(__file__).resolve().parent
image=Path(sys.argv[1]).resolve()
snap=json.loads((root/"field-first-fault.json").read_text(encoding="utf-8"))
sys.argv=[__file__,str(image)]
from arm_loader import write,read,call,machine,symbols

raw=bytes.fromhex(snap["g_zone2_route_trace"])
header=struct.unpack_from("<14I4B",raw)
mask=header[7]
map_at,leg,reply,geometry,route,plan=[0x20019300,0x20019340,0x20019380,0x20019400,0x20019500,0x20019A00]
identity=struct.pack("<5I3Bx",header[8],header[9],header[10],header[11],header[12],*header[14:17])
machine.mem_write(map_at,identity+struct.pack("<IB3x",mask,1))
_,_,_,_,_,seq,status,src,dst,count,_,_,*waypoints=struct.unpack_from("<5IH6B24B",raw,60+2*52)
write(leg,"BB2xff",src,dst,90,-90)
wire=struct.pack("<HBBBB24s",seq,status,src,dst,count,bytes(waypoints[:count]))
ready=struct.pack("<IIIBBBBB3x",1,8,0,1,1,0,0,0)
machine.mem_write(reply,identity+wire+b"\0\0"+ready)
write(geometry,"17fI8f",283,254,5,1,5,5,2,1.5,90,-90,2500,1,40,.05,640,20,5,200,
      0,0,0,2120,1200,376.5,1200,2000)
assert call("Zone2NavPath_PrepareRadarLeg",map_at,leg,3,reply,geometry,route,plan)==0
ref=symbols["s_trajectory"][0]
assert call("Zone2MotionReference_PrepareRoute",plan,ref,route)==1
index=snap["s_section"]
duration,first,count_spans,terminal,_,_=read(ref+16+24*index,"IIIIfI")
start=snap["s_section_ms"]
fault=snap["g_zone2_first_fault_ms"]
wheel_ms=snap["g_can_poll_tick"][1]
assert wheel_ms == fault and terminal and count_spans == 1
sample=0x2001AF00
assert call("Zone2MotionReference_Sample",ref,index,duration,sample)
assert (first_ms:=fault-start-duration)>0
out={"image":str(image),"path":[src,*waypoints[:count]],"section":index,
     "nominal_reference_duration_ms":duration,"fault_elapsed_ms":fault-start,
     "fault_after_nominal_line_ms":first_ms,"endpoint_mm_yaw_rad":read(sample,"3f"),
     "measured_yaw_deg":snap["s_live_map_heading_deg"],"wheel_flags":snap["g_can_poll_flags"],
     "confirmed_stall_mask":snap["stall_confirmed_mask"],"scope":
     "Nominal-reference replay with recorded route, configured station and time. Measured pose and commands are not reconstructed.",
     "hardware_accessed":False}
(root/"field-reference-replay.json").write_text(json.dumps(out,indent=2)+"\n",encoding="utf-8")
print(json.dumps(out))
