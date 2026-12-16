"""MCU-cycle status and observation framing. The Pi never encodes a motor command."""
from binascii import crc_hqx
import math

STATUS_FIELDS=('run','state','pose','prep','item','color0','color1','color2','accepted','done','phase')
STATUS_FIELDS2=STATUS_FIELDS+('scheduled','start_in_ms')
STATUS_FIELDS3=STATUS_FIELDS2+('beep_started','beep_done','beep_age_ms')

def frame(prefix,values):
    body=(prefix+','+','.join(str(int(x)) for x in values)+',').encode('ascii')
    return body+f'{crc_hqx(body,0xffff):04X}\r\n'.encode('ascii')

def decode_status(line):
    body,crc=line.strip().rsplit(b',',1)
    if len(crc)!=4 or crc_hqx(body+b',',0xffff)!=int(crc,16):
        raise ValueError('status CRC')
    fields=body.decode('ascii').split(',')
    names=STATUS_FIELDS3 if fields[0]=='SC3' else STATUS_FIELDS2 if fields[0]=='SC2' else STATUS_FIELDS
    if fields[0] not in ('SC1','SC2','SC3') or len(fields)!=len(names)+1:
        raise ValueError('status shape')
    result=dict(zip(names,map(int,fields[1:])))
    if any(x<0 or x>0xffffffff for x in result.values()):raise ValueError('status integer')
    if not 0<=result['state']<=9 or not 0<=result['item']<=3:raise ValueError('status state')
    result['colors']=[result[f'color{i}'] for i in range(3)]
    return result

def observation(run,pose,sequence,valid,right_mm,forward_mm,error_mm,stationary,colors,age_ms):
    if len(colors)!=3:raise ValueError('three regions required')
    return frame('OC1',(run,pose,sequence,int(valid),round(right_mm*1000),round(forward_mm*1000),
        round(error_mm*1000),int(stationary),*colors,age_ms))

def pickup_heading_observation(run,pose,sequence,right_mm,forward_mm,error_mm,age_ms,turn_deg):
    """OC4 adds a signed CCW millidegree observation for source alignment."""
    turn=round(turn_deg*1000)
    if not -90000<=turn<=90000:
        raise ValueError('Source heading outside line-angle range')
    fields=(run,pose,sequence,1,round(right_mm*1000),round(forward_mm*1000),
            round(error_mm*1000),0,0,0,0)
    wire_age=0
    for _ in range(3):
        packet=frame('OC4',(*fields,age_ms+wire_age,turn))
        wire_age=math.ceil(len(packet)*10*1000/115200)
    return frame('OC4',(*fields,age_ms+wire_age,turn))

def continuous_observation(run,pose,sequence,valid,actual_colors,age_ms,target_color,start_delay_ms):
    if len(actual_colors)!=3 or len(start_delay_ms)!=3:raise ValueError('three actual regions and future crossings')
    return frame('OC2',(run,pose,sequence,int(valid),0,0,0,int(valid),*actual_colors,age_ms,
        target_color,*start_delay_ms))


def gated_observation(run,pose,sequence,valid,actual_colors,age_ms,target_color,start_delay_ms,gate,stable_ms,stop_age_ms,rotation_mdeg,*,alignment=None):
    if len(actual_colors)!=3 or len(start_delay_ms)!=3 or gate not in (0,1,2):
        raise ValueError('invalid first-pick evidence')
    xyz=(0,0,0) if alignment is None else tuple(round(mm*1000) for mm in alignment)
    return frame('OC3',(run,pose,sequence,int(valid),*xyz,int(valid),*actual_colors,age_ms,
        target_color,*start_delay_ms,gate,stable_ms,stop_age_ms,rotation_mdeg))
