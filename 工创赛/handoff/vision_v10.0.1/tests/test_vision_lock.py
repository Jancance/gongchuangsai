from __future__ import annotations
import math
from pathlib import Path
import sys
import unittest

HERE=Path(__file__).resolve()
PI=HERE.parents[1]/'pi'
sys.path.insert(0,str(PI))
import numpy as np
from station_metric_window import MetricWindow
from align9 import Servo, FINAL_LOCK_FRAMES, XY_TOLERANCE_MM

class MetricJumpRecoveryTests(unittest.TestCase):
    def setUp(self):
        self.window=MetricWindow()
        self.context=(3,8,2,1)
        self.centers=((10.,10.),(20.,20.),(30.,30.))

    def push(self,frame,metric):
        captured=100.0+frame*.03
        return self.window.push(self.context,frame,captured,captured+.02,
                                metric,self.centers,metric[2],True)

    def test_reason7_discards_stale_anchor_then_reacquires_three_fresh_frames(self):
        for frame in (1,2,3):
            out=self.push(frame,(60.,0.,-.55))
        self.assertTrue(out['ready'])
        self.assertIsNotNone(self.window.last_accepted)

        jump=self.push(4,(.025,.165,-.553))
        self.assertEqual(jump['reason'],7)
        self.assertTrue(jump['jump_rearmed'])
        self.assertFalse(jump['ready'])
        self.assertEqual(jump['samples'],0)
        self.assertIsNone(self.window.last_accepted)

        self.assertFalse(self.push(5,(.025,.165,-.553))['ready'])
        self.assertFalse(self.push(6,(.026,.164,-.552))['ready'])
        recovered=self.push(7,(.024,.166,-.554))
        self.assertTrue(recovered['ready'])
        self.assertEqual(recovered['samples'],3)

    def test_new_window_still_rejects_unstable_xy(self):
        self.window.reset(self.context)
        self.push(1,(.0,0.,0.))
        self.push(2,(4.0,0.,0.))
        out=self.push(3,(8.0,0.,0.))
        self.assertFalse(out['ready'])
        self.assertGreater(out['xy_spread_um'],2000)

class FixedServo(Servo):
    def __init__(self):
        super().__init__({'colors':[]})
        self.next_found=None
    def rings(self,image,record):
        return self.next_found

def line_for_yaw(deg):
    theta=math.radians(deg)
    return np.array([[0.,0.],[100*math.cos(theta),100*math.sin(theta)],
                     [200*math.cos(theta),200*math.sin(theta)]])

class AlignGateTests(unittest.TestCase):
    def setUp(self):
        self.servo=FixedServo()
        self.pipe=type('P',(),{})()
        self.pipe.target=np.array([500.,300.])
        self.pipe.planar=np.array([[.4,0.],[0.,.4]]) # px per body mm
        self.pipe.target_yaw=0.
        self.pipe.response=np.diag([1.,1.,2.])
        self.image=np.zeros((100,100,3),dtype=np.uint8)
        self.frame=0

    def step(self,err_mm=(0.,0.),yaw_deg=0.,full=True,line=True):
        self.frame+=1
        acquired=200.0+self.frame*.05
        row=line_for_yaw(yaw_deg) if line else None
        self.servo.next_found=(self.pipe.target+self.pipe.planar@np.asarray(err_mm),row,full)
        record={'calibration_verified':True,'alignment_response_ready':True,
                'metric_candidate_valid':bool(full),'original_static_stable':bool(full)}
        packet=self.servo.process(3,8,2,self.image,self.pipe,record,acquired,
                                  now=lambda:acquired+.02)
        return packet,record

    def test_xy_is_corrected_before_yaw(self):
        _,xy=self.step((11.,0.),2.)
        self.assertEqual(xy['v9_reason'],'xy')
        self.assertGreater(math.hypot(*xy['v9_command'][:2]),0.)
        self.assertEqual(xy['v9_command'][2],0.)

        _,yaw=self.step((4.,0.),2.)
        self.assertEqual(yaw['v9_reason'],'yaw')
        self.assertEqual(yaw['v9_command'][:2],[0.,0.])
        self.assertNotEqual(yaw['v9_command'][2],0.)

    def test_yaw_hysteresis_and_three_frame_lock(self):
        # Enter at 1.5, stay active in the band, exit at 1.0.
        self.step((4.,0.),1.6)
        self.assertTrue(self.servo.yaw_active)
        _,band=self.step((4.,0.),1.2)
        self.assertTrue(self.servo.yaw_active)
        self.assertNotEqual(band['v9_command'][2],0.)
        _,exit_frame=self.step((4.,0.),.9)
        self.assertFalse(self.servo.yaw_active)
        self.assertEqual(exit_frame['v9_status'],2)
        self.assertEqual(exit_frame['v9_final_frames'],1)
        _,second=self.step((4.,0.),.9)
        self.assertEqual(second['v9_status'],2)
        _,third=self.step((4.,0.),.9)
        self.assertEqual(third['v9_status'],1)
        self.assertEqual(third['v9_final_frames'],FINAL_LOCK_FRAMES)

    def test_initial_deadband_does_not_stall_and_retries_after_three_failed_final_frames(self):
        # Initial 1.2 degree error seeds correction from final-gate threshold.
        _,first=self.step((4.,0.),1.2)
        self.assertTrue(self.servo.yaw_active)
        self.assertNotEqual(first['v9_command'][2],0.)

        # After a valid exit, a persistent deadband error gets a debounced retry.
        self.step((4.,0.),.9)
        self.step((4.,0.),1.2)
        self.step((4.,0.),1.2)
        _,retry=self.step((4.,0.),1.2)
        self.assertTrue(self.servo.yaw_active)
        self.assertNotEqual(retry['v9_command'][2],0.)

    def test_metric_only(self):
        self.assertEqual(XY_TOLERANCE_MM,10.0)
        for n in (1,2,3):
            wire,r=self.step((6.,8.),.99)
            self.assertAlmostEqual(r['v9_error_xy_mm'],10.,places=8)
            self.assertGreater(abs(r['v9_error'][1]),2.)
            self.assertEqual(r['v9_status'],1 if n==3 else 2)
            self.assertEqual(wire.split(b',')[16:18],[b'10000',str(n).encode()])
        _,r=self.step((10.01,0.),.5)
        self.assertEqual(r['v9_reason'],'xy')
        self.assertEqual(r['v9_final_frames'],0)

    def test_incomplete_geometry_never_locks_even_with_small_pixel_error(self):
        _,record=self.step((.1,.1),.2,full=False,line=False)
        self.assertEqual(record['v9_reason'],'approach')
        self.assertEqual(record['v9_status'],2)
        self.assertEqual(record['v9_command'],[0.,0.,0.])
        self.assertEqual(record['v9_final_frames'],0)

class CaptureSemanticsTests(unittest.TestCase):
    def test_v9_status2_does_not_overwrite_static_metric_validity(self):
        source=(PI/'source_fast_cycle_view_20261115.py').read_text(encoding='utf-8')
        self.assertIn("v9_locked=(record.get('v9_status')==1)",source)
        self.assertIn("v9_observation_valid=bool(record.get('v9_status'))",source)
        self.assertNotIn("metric_candidate_valid=bool(record['v9_status'])",source)
if __name__=='__main__':
    unittest.main(verbosity=2)
