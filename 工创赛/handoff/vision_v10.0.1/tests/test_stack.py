"""Offline synthetic stack checks. No camera or robot needed."""
import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'pi'))
import numpy as np
import cv2
from align9 import Servo
from route9 import packet
colors={'colors':[dict(color_id=i,ranges=[dict(lower=[h,180,180],upper=[h+3,255,255])]) for i,h in [(1,0),(2,60),(3,120)]]}
profile=dict(size=[320,200],target=[160,100],planar=[[1,0],[0,1]],yaw=0,diameter_px=40)
s=Servo(colors,None)
image=np.zeros((200,320,3),dtype=np.uint8)
def check(expected,reason):
    record=dict(calibration_verified=True)
    t=s.last+.04
    wire=s.process(6,20,4,image,None,record,t,now=lambda:t+.01)
    assert record['v9_status']==expected and record['v9_reason']==reason,(record,wire)
    print(reason,expected,record['v9_hwt'])
check(0,'need_top_calibration_or_base')
s.top=profile
s.receive(packet('B91',5,'123','123'))
check(0,'need_top_calibration_or_base')
s.receive(packet('B91',6,'123','123'))
s.top=dict(profile,size=[640,480])
check(0,'top_size')
s.top=profile
check(0,'missing')
cv2.circle(image,(160,100),20,(0,255,0),-1)
cv2.circle(image,(240,100),20,(0,255,0),-1)
check(0,'missing')
image[:,210:]=0
check(2,'confirm')
check(2,'confirm')
check(1,'locked')
