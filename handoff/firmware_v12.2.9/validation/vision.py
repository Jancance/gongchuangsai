from pathlib import Path
import glob,sys,cv2,numpy as np,json,time
sys.path.insert(0,'pi')
import align9
from route9 import packet,unpack
from ring_fit import row,search
from stack_top import material
refs=json.loads(Path('pi/pixel101.json').read_text())
colors=json.loads(Path('validation/replay-colors.json').read_text(encoding='utf-8-sig'))
servo=align9.Servo(colors,refs)
servo.receive(packet('B91',6,'162','123'))
def step(im,pose=24,mode=4,run=6):
    rec={}
    w=servo.process(run,pose,mode,im,None,rec,time.perf_counter(),now=time.perf_counter)
    json.dumps(rec)
    f=unpack(w)
    assert f[0]=='OX2' and int(f[11])==mode and int(f[13])==rec['ring_phase']
    return rec
files=sorted(glob.glob('../../tmp/v122*stack*/*.png'))
assert len(files)==8
def shift(im,delta):
    return cv2.warpAffine(im,np.float32([[1,0,delta[0]],[0,1,delta[1]]]),(1920,1080))
for f in files:
    servo.reset()
    im=cv2.imread(f)
    a=step(im)
    assert a['ring_phase']==1 and a['v9_status'] and not a['middle_inferred'] and not a['pixel_in_window'],a
    d=np.asarray(refs['3']['target'])-a['v9_center']
    moved=shift(im,np.rint(d))
    if np.linalg.norm(d)>140:step(shift(im,np.rint(d/2)))
    b=step(moved)
    assert b['ring_phase']==1 and b['pixel_in_window'] and abs(b['row_angle_deg'])<=1,b
    c=step(moved)
    assert c['ring_phase']==2 and c['v9_status'],c
    raw=material(im,servo.colors,servo.base[1],dict(refs['4'],target=a['v9_center']))
    assert raw is not None
    center=raw[0]
    assert np.linalg.norm(c['v9_center']-center-np.rint(d))<2
    e=step(shift(im,np.rint(np.asarray(refs['4']['target'])-center)))
    assert e['ring_phase']==2 and e['pixel_in_window'],e
    print(Path(f).name,'raw row',np.round(a['v9_center'],2),'raw top',np.round(center,2),'translated stages',b['ring_phase'],c['ring_phase'],e['ring_phase'])
blank=np.zeros_like(im)
assert not step(blank)['v9_status']
servo.reset()
occluded=im.copy()
cv2.circle(occluded,tuple(np.rint(a['v9_center']).astype(int)),140,(200,200,200),-1)
t=step(occluded)
assert t['middle_inferred'] and t['ring_phase']==1,t
assert np.linalg.norm(np.array(t['v9_center'])-a['v9_center'])<3
assert not step(occluded,25,2,5)['v9_status'] or servo.fine is None
assert not step(blank,26,4)['v9_status']
print('PASS 8 old frames and translated copies, outer pair only, blank, pose reset')
# Empty printed rings and inner-band substitution
floor=np.full_like(im,215)
for x in [607,965,1323]:
    for rad in [40,53,64,76,100]:
        cv2.circle(floor,(x,540),rad,(22,22,22),3,cv2.LINE_AA)
for mode,run in [(2,2),(3,3)]:
    servo.reset()
    a=step(floor,4,mode,run)
    assert a['ring_phase']==1 and a['pixel_in_window'],a
    b=step(floor,4,mode,run)
    assert b['ring_phase']==2 and b['pixel_in_window'],b
    old=align9.detect
    align9.detect=lambda *args:[(np.array([965.,540.]),130.,True,1.,True)]
    b=step(floor,4,mode,run)
    assert b['ring_phase']==2 and b['pixel_in_window'] and 195<b['observed_diameter_px']<205,b
    align9.detect=old
    print('PASS simulated empty row, real fine detector and substituted inner diameter',mode)
servo.reset()
old=align9.detect
align9.detect=lambda *args:[(np.array([1056.77,436.33]),202.,True,1.,True)]
servo.key=(5,17,2)
servo.last=servo.hint_time=1444.8335184
servo.hint=np.array([1056.77,436.33])
def sample(run,pose,t):
    rec={}
    servo.process(run,pose,2,blank,None,rec,t,now=lambda:t+.05)
    return rec
r=sample(5,18,1444.959061228)
assert r['v9_status'] and r['ring_phase']==0 and not r['pixel_in_window']
assert not sample(5,19,1445.6)['v9_status']
servo.hint=np.array([1056.77,436.33]);servo.hint_time=1445.6
assert not sample(6,20,1445.7)['v9_status']
align9.detect=old
print('PASS pose 17 to 18 search only, 500 ms expiry and different ticket')

import tempfile
from types import SimpleNamespace as NS
from source_fast_cycle_view_20261115 import VisionSamples
with tempfile.TemporaryDirectory() as directory:
    writer=VisionSamples(Path(directory))
    record=dict(ring_phase=2,ring_roi=(700,300,1180,780),v9_status=2)
    writer.submit(NS(run=2,mode=2),im,record)
    writer.worker.join()
    assert len(list(Path(directory).glob('*.png')))==2
print('PASS full and ROI sample writer')
import stack_top
test=np.full((258,258,3),210,np.uint8)
cv2.circle(test,(129,129),68,(150,60,20),-1,cv2.LINE_AA)
cv2.circle(test,(127,126),43,(240,120,40),-1,cv2.LINE_AA)
mask=np.zeros((258,258),np.uint8)
cv2.circle(mask,(129,129),68,255,-1)
pts=list(stack_top.interior(test,mask,86))
assert len(pts)==1 and np.linalg.norm(stack_top.circle(pts[0])[0]-[127,126])<3
print('PASS synthetic connected side and top with internal edge')
for f in Path('pi').glob('*.py'):compile(f.read_bytes(),str(f),'exec')
print('PASS all Pi syntax; OpenCV',cv2.__version__)

