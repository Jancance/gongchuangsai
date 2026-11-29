import importlib.util
import binascii
from pathlib import Path
import sys
import tempfile
import time
import unittest

SCRIPT = Path(__file__).resolve().parents[1] / "p1_turn_pd_tune_dryrun.py"
spec = importlib.util.spec_from_file_location("turn_tune", SCRIPT)
mod = importlib.util.module_from_spec(spec)
spec.loader.exec_module(mod)

sys.path.insert(0,str(SCRIPT.parent))
from p1_serial_motion import (FIELDS,SEQUENCE_FIELDS,CAN_DIAG_FIELDS,ACTION_FIELDS,
                              DISPLAY_FIELDS,DISTANCE_FIELDS)

TMQ_FIELDS=(FIELDS+SEQUENCE_FIELDS+CAN_DIAG_FIELDS+ACTION_FIELDS+DISPLAY_FIELDS+
            DISTANCE_FIELDS+["distance_fault_reason","can_stack_words","debug_plan_id"])

class FakeTransport:
    def __init__(self,bad_profile=False,missing_stop=False,serial_loss=False,invalid_frames=0,reject_query=False):
        self.identity=mod.IDENTITY;self.max_rpm=172
        self.bad_profile=bad_profile;self.missing_stop=missing_stop;self.serial_loss=serial_loss
        self.invalid_frames=invalid_frames;self.reject_query=reject_query
        self.queue=[];self.commands=[];self.seq=10;self.tick=1000;self.plan=0;self.stage=2000;self.locked=2000;self.stage_d=100;self.locked_d=100
        self.remote=0;self.phase=0;self.backend=0;self.active=0;self.result=0;self.stop=0;self.remote_result=0
        self.vm=0;self.pe2=0;self.sequence_state=0;self.completed=0;self.running_reads=0
        self.token=(0,0);self.keep_count=0;self.closed=False
        self.coalesce_tq_tmq=False
        self.rearm_pending=False;self.rejected=0
    def _tmq(self):
        self.seq+=1;self.tick+=100
        r={k:0 for k in TMQ_FIELDS}
        source_valid=0 if self.invalid_frames else 1
        if self.invalid_frames:self.invalid_frames-=1
        r.update(seq=self.seq,tick_ms=self.tick,phase=self.phase,source_valid=source_valid,angle_age_ms=1,rate_age_ms=1,
            vm_request=self.vm,pe2_active=self.pe2,backend_state=self.backend,backend_active=self.active,
            backend_result=self.result,stop_mask=self.stop,remote_state=self.remote,remote_result=2 if self.remote==3 else self.remote_result,
            token_seq=self.token[0],token_tick=self.token[1],debug_plan_id=self.plan,remote_rejected=self.rejected,
            sequence_state=self.sequence_state,sequence_completed=self.completed)
        r.update(yaw_mdeg=0,target_mdeg=-90000,error_mdeg=-90000,rate_mdps=0)
        if self.active and self.running_reads >= 2:
            if self.running_reads == 2:
                r.update(yaw_mdeg=-1000,error_mdeg=-89000,rate_mdps=-5000)
            elif self.running_reads == 3:
                r.update(yaw_mdeg=-45000,error_mdeg=-45000,rate_mdps=-10000)
            else:
                r.update(yaw_mdeg=-89000,error_mdeg=-1000,rate_mdps=-2000)
        if self.phase == 3:
            r.update(yaw_mdeg=-90000,error_mdeg=0,rate_mdps=0)
        prefix=b"TMQ,"+b",".join(str(r[k]).encode() for k in TMQ_FIELDS)+b","
        return prefix+f"{binascii.crc_hqx(prefix,0xFFFF):04X}\r\n".encode()
    def _tq1(self):
        field=0 if self.bad_profile else 3
        vals=[field,0,0,3,1,self.max_rpm,1,self.plan,self.stage,self.locked,self.stage_d,self.locked_d,self.seq,self.tick,1,self.remote,3 if self.remote==3 else self.remote]
        prefix=(f"TQ1,{self.identity},"+",".join(map(str,vals))+",").encode()
        return prefix+f"{binascii.crc_hqx(prefix,0xFFFF):04X}\r\n".encode()
    def read(self):
        if self.queue:return self.queue.pop(0)
        if self.active:
            time.sleep(.055)
            self.running_reads+=1
            if self.serial_loss and self.running_reads>=1:raise OSError("simulated link loss")
            if self.running_reads>=6:
                self.phase=3;self.backend=9;self.active=0;self.result=1
                self.stop=7 if self.missing_stop else 15;self.remote=3;self.sequence_state=3;self.completed=1
                self.vm=0;self.pe2=0
            return self._tmq()
        time.sleep(.1)
        return self._tmq()
    def write(self,data):
        line=data.decode().strip();self.commands.append(line)
        _,seq,tick,verb,_crc=line.split(",",4);token=(int(seq),int(tick))
        if verb.startswith("PLAN"):
            self.plan=int(verb[4:]);self.queue.append(self._tmq())
        elif verb=="TUNE?":
            if self.reject_query:
                self.rejected+=1;self.remote_result=5;self.queue.append(self._tmq())
            else:
                tq=self._tq1()
                if self.coalesce_tq_tmq:self.coalesce_tq_tmq=False;self.queue.append(tq+self._tmq())
                else:self.queue.append(tq)
        elif verb.startswith("TUNED"):
            if self.remote in (1,2) or self.rearm_pending:self.rejected+=1
            else:self.stage_d=int(verb[5:])
        elif verb.startswith("TUNE"):
            if self.remote in (1,2) or self.rearm_pending:self.rejected+=1
            else:self.stage=int(verb[4:])
        elif verb=="ARM":
            self.token=token;self.remote=1;self.queue.append(self._tmq())
        elif verb=="START":
            self.remote=2;self.phase=2;self.backend=6;self.active=1;self.vm=1;self.pe2=1
            self.sequence_state=1;self.completed=0
            self.locked=self.stage;self.locked_d=self.stage_d;self.running_reads=0;self.queue.append(self._tmq())
        elif verb=="KEEP":self.keep_count+=1
        elif verb=="STOP":
            self.active=0;self.phase=5;self.backend=9;self.result=1
            self.remote=3;self.sequence_state=3;self.completed=1
            if not self.missing_stop:self.stop=15
            self.vm=0;self.pe2=0;self.queue.append(self._tmq())
        elif verb=="REARM":
            self.remote=self.phase=self.backend=self.active=self.result=self.stop=0
            self.sequence_state=self.completed=self.vm=self.pe2=0;self.queue.append(self._tmq())
    def close(self):self.closed=True

class StartAcceptedWriteError(FakeTransport):
    def write(self,data):
        super().write(data)
        if data.decode().split(",")[3]=="START":
            raise OSError("START accepted before write failure")

class DuplicateRunningFrameTransport(FakeTransport):
    def write(self,data):
        super().write(data)
        if data.decode().split(",")[3]=="START":
            self.last_frame=self.queue[-1]
            self.duplicate_next=True
    def read(self):
        if getattr(self,"duplicate_next",False):
            self.duplicate_next=False
            return self.last_frame
        return super().read()

class InterruptDuringRunTransport(FakeTransport):
    def read(self):
        if self.active and not getattr(self,"interrupted",False):
            self.interrupted=True
            raise KeyboardInterrupt()
        return super().read()

class FakeDriver:
    def __init__(self, fail=None, mismatch=False):
        self.fail, self.mismatch = fail, mismatch
        self.calls=[]
        self.staged=2000;self.staged_d=100
        self.locked=2000;self.locked_d=100
    def set(self,kp,kd): self.calls.append(("set",kp,kd));self.staged=kp;self.staged_d=kd;return self.fail!="set"
    def readback(self):
        self.calls.append(("get",))
        return dict(identity="TURN90PD2",field_mode=3,integrated_enable=0,stage1_enable=0,
                    test_mode=3,turn90_active=1,max_rpm=172,rpm_to_raw=1,plan=21,
                    staged_milli=self.staged+(1 if self.mismatch else 0),locked_milli=self.locked,
                    staged_d_milli=self.staged_d,locked_d_milli=self.locked_d,
                    tmq_seq=1,tmq_tick=100,backend_session=0,remote_state=0,combined_state=0)
    def run_once(self,plan,kp,kd):
        self.calls.append(("run",plan,kp,kd))
        self.locked=kp;self.locked_d=kd # Firmware locks only after the accepted START.
        return {"complete":self.fail!="run", "parameter_locked":not self.mismatch,
                "identity":"TURN90PD2","field_mode":3,"plan":plan,
                "locked_milli":kp+(1 if getattr(self,"lock_mismatch",False) else 0),"locked_d_milli":kd,
                "backend_state":9,"backend_result":1,"backend_active":0,"stop_mask":15,
                "feedback_rpm":[0,0,0,0],"trip":0,"cause":0,"duration_ms":6000,"final_error_mdeg":300,"motion_start_delay_ms":1900,"motion_to_target_ms":1600-(kp-2000),"motion_to_stable_ms":2000-(kp-2000),"motion_to_terminal_ms":5000-(kp-2000),"motion_target_ms":750,"motion_target_met":False,"peak_abs_rate_dps":216.552}
    def rearm(self): self.calls.append(("rearm",));return self.fail!="rearm"

class TuneTests(unittest.TestCase):
    def test_live_cli_requires_one_direction_and_one_candidate(self):
        import subprocess
        for extra in (("--direction", "both"), ("--max-candidates", "2")):
            p=subprocess.run([sys.executable,str(SCRIPT),"--execute","--port","COM17",*extra],
                capture_output=True,text=True)
            self.assertEqual(p.returncode,2)
            self.assertIn("exactly one direction and one PD candidate",p.stderr)
    def test_single_axis_dry_run_holds_the_other_gain(self):
        import subprocess
        import json
        p=subprocess.run([sys.executable,str(SCRIPT),"--direction","cw","--tune-axis","d",
            "--fixed-p","2000","--start-index","0","--max-candidates","1"],
            capture_output=True,text=True,check=True)
        result=json.loads(p.stdout)
        self.assertFalse(result["port_opened"])
        self.assertEqual(result["directions"][0]["candidates_pd_milli"],[{"kp":2000,"kd":0}])
    def test_firmware_query_precedes_write_lock_and_turn_service_isolated(self):
        repo=SCRIPT.parents[2]
        serial=(repo/"3.stm32f407工程/CHASSIS/USER/app_serial_runtime.c").read_bytes()
        query=serial.index(b'else if(strcmp(p,"TUNE?")==0)')
        lock=serial.index(b'else if(g_serial_motion_state==1U || g_serial_motion_state==2U || g_turn_tune_rearm_request)')
        self.assertLess(query,lock)
        main=(repo/"3.stm32f407工程/CHASSIS/USER/main.c").read_bytes()
        task=main[main.index(b"static void App_TestTaskB"):main.index(b"static void App_TestTaskB")+1600]
        self.assertIn(b"#if APP_ZONE2_MISSION_ENABLE && !APP_TURN_TUNE_ACTIVE",task)
        service=(repo/"3.stm32f407工程/CHASSIS/USER/app_chassis_service.c").read_bytes()
        self.assertIn(b'#if APP_BASELINE40_ACTIVE || APP_TURN_TUNE_ACTIVE\n                App_CombinedTestStep();\n#else\n                StartupAxes_Service',service)
        candidate=repo/"_speed_upgrade_work_20261125/turn_tune_prepare_20261128/build_candidate_keydiag_20261129/3.stm32f407工程/CHASSIS/USER"
        runtime=(candidate/"app_serial_runtime.c").read_bytes()
        self.assertIn(b'TQ1,TURN90PD2,',runtime)
        self.assertIn(b'g_turn_tune_locked_kd_milli=g_turn_tune_staged_kd_milli',runtime)
        self.assertIn(b'p[4]==\'D\'',runtime)
        self.assertIn(b'(is_d ? (value>1000U)',runtime)
        brake=(candidate/"turn_brake.h").read_bytes()
        self.assertIn(b'MotionProfileLimits limits={190.0f,1000.0f,12000.0f}',brake)
    def test_active_query_is_read_only_and_active_write_is_rejected(self):
        for remote,pending in ((1,False),(2,False),(3,True)):
            fake=FakeTransport();fake.remote=remote;fake.rearm_pending=pending
            fake.stage=2250;fake.locked=2000;fake.stage_d=700;fake.locked_d=100
            fake.write(mod.rc1(fake.seq,fake.tick,"TUNE?"))
            read=mod.parse_tq1(fake.read())
            self.assertEqual((read["staged_milli"],read["locked_milli"],read["staged_d_milli"],read["locked_d_milli"]),(2250,2000,700,100))
            self.assertEqual(fake.rejected,0)
            fake.write(mod.rc1(fake.seq,fake.tick,"TUNE3000"))
            fake.write(mod.rc1(fake.seq,fake.tick,"TUNED0500"))
            self.assertEqual((fake.stage,fake.locked,fake.stage_d,fake.locked_d),(2250,2000,700,100))
            self.assertEqual(fake.rejected,2)
    def live(self,fake,timeout=1.0,identity=mod.IDENTITY):
        temp=tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        d=mod.SerialDriver(None,temp.name,"cw",transport=fake,run_timeout_s=timeout,identity=identity)
        self.addCleanup(d.close)
        return d
    def test_fake_transport_complete_set_arm_start_keep_lock_rearm_flow(self):
        fake=FakeTransport();d=self.live(fake)
        result=mod.Sweep(d).run("cw",((2000,100),))
        self.assertEqual(result["results"][0]["status"],"complete")
        verbs=[x.split(",")[3] for x in fake.commands if x.startswith("RC1,")]
        self.assertIn("PLAN21",verbs);self.assertIn("TUNE2000",verbs);self.assertIn("TUNE?",verbs)
        self.assertIn("ARM",verbs);self.assertIn("START",verbs);self.assertIn("KEEP",verbs);self.assertIn("REARM",verbs)
    def test_fresh_token_waits_for_contiguous_tmq_after_discontinuity(self):
        fake=FakeTransport()
        fake.seq=893;fake.tick=89210;stale=fake._tmq()
        fake.seq=1464;fake.tick=146310;live=fake._tmq();current=fake._tmq()
        fake.queue=[stale,live,current]
        d=self.live(fake)
        d._tmq()
        token=d._write("TUNE?")
        self.assertGreaterEqual(token[0],1469)
        self.assertGreater(token[1],146510)
        self.assertIn(f"RC1,{token[0]},{token[1]},TUNE?,",fake.commands[-1])
        self.assertTrue(any('"kind": "tmq_discontinuity"' in line for line in d.log_dir.joinpath("events.jsonl").read_text().splitlines()))
    def test_live_preflight_queries_profile_before_any_write(self):
        fake=FakeTransport();fake.plan=21;d=self.live(fake)
        profile=d.preflight("cw")
        self.assertTrue(mod.valid_profile_readback(profile,"cw"))
        verbs=[x.split(",")[3] for x in fake.commands if x.startswith("RC1,")]
        self.assertEqual(verbs,["TUNE?"])
    def test_d0_readback_and_wireless_write_roundtrip(self):
        fake=FakeTransport();fake.plan=21;fake.stage_d=fake.locked_d=0;d=self.live(fake)
        profile=d.preflight("cw")
        self.assertTrue(mod.valid_profile_readback(profile,"cw"))
        self.assertTrue(d.set(2250,0))
        readback=d.readback()
        self.assertTrue(mod.valid_readback(readback,"cw",(2250,0)))
        self.assertEqual(fake.stage_d,0)
        verbs=[x.split(",")[3] for x in fake.commands if x.startswith("RC1,")]
        self.assertIn("TUNED0000",verbs)
    def test_sequential_p_validates_fixed_p_and_d(self):
        fake=FakeTransport()
        fake.identity=mod.SEQUENTIAL_P_IDENTITY
        fake.plan=21
        fake.max_rpm=200
        fake.stage=fake.locked=2400
        fake.stage_d=fake.locked_d=0
        driver=self.live(fake,identity=fake.identity)
        self.assertEqual(driver.preflight("cw")["locked_milli"],2400)
        result=mod.Sweep(driver,fake.identity).run("cw",((2400,0),))
        self.assertEqual(result["results"][0]["status"],"complete")
        verbs=[line.split(",")[3] for line in fake.commands]
        self.assertIn("TUNE2400",verbs)
        self.assertIn("TUNED0000",verbs)
        self.assertEqual(verbs.count("START"),1)
        self.assertEqual(fake.locked,2400)

    def test_sequential_p_preflight_refuses_sync_identity_before_motion(self):
        fake=FakeTransport()
        fake.identity="TURN90P200"
        fake.plan=21
        fake.max_rpm=200
        fake.stage=fake.locked=2400
        fake.stage_d=fake.locked_d=0
        driver=self.live(fake,identity=mod.SEQUENTIAL_P_IDENTITY)
        with self.assertRaisesRegex(ValueError,"TQ1 schema or identity"):
            driver.preflight("cw")
        self.assertEqual([line.split(",")[3] for line in fake.commands],["TUNE?"])

    def test_motion_timing_excludes_powerup_and_is_wrap_safe(self):
        t=mod.TurnMotionTiming()
        def row(tick,yaw,err,rate):
            return {"seq":tick//100,"phase":2,"remote_state":2,"sequence_state":1,"tick_ms":tick,
                    "yaw_mdeg":yaw,"error_mdeg":err,"rate_mdps":rate}
        t.feed(row(1000,179500,-90000,0))
        t.feed(row(1100,179900,-90000,0))
        t.feed(row(1200,-179900,-89000,-10000))
        self.assertEqual(t.motion_start_tick,1200)
        t.feed(row(1300,-170000,-1001,-4000))
        t.feed(row(1400,-170500,-900,-2000))
        t.feed(row(1500,-170600,-800,-1500))
        t.feed(row(1600,-170700,-700,-1000))
        metrics=t.finish(1800)
        self.assertEqual(metrics["motion_start_delay_ms"],200)
        self.assertEqual(metrics["motion_to_target_ms"],200)
        self.assertEqual(metrics["motion_to_stable_ms"],400)
        self.assertEqual(metrics["motion_to_terminal_ms"],600)
    def test_motion_timing_rejects_duplicate_tmq(self):
        t=mod.TurnMotionTiming()
        r={"seq":1,"tick_ms":100,"phase":2,"remote_state":2,"sequence_state":1,
           "yaw_mdeg":0,"error_mdeg":0,"rate_mdps":0}
        t.feed(r)
        with self.assertRaisesRegex(RuntimeError,"did not advance"):
            t.feed(r.copy())
    def test_preflight_reports_existing_protocol_rejection_without_writing(self):
        fake=FakeTransport()
        fake.plan=21
        fake.remote_result=4
        fake.rejected=13
        d=self.live(fake)
        with self.assertRaisesRegex(RuntimeError,"protocol rejection: remote_result=4, remote_rejected=13"):
            d.preflight("cw")
        self.assertEqual(fake.commands,[])

    def test_preflight_query_rejection_stops_before_plan_or_parameter_write(self):
        fake=FakeTransport(reject_query=True);fake.plan=21;d=self.live(fake)
        with self.assertRaisesRegex(RuntimeError,"remote command rejected"):
            d.preflight("cw")
        verbs=[x.split(",")[3] for x in fake.commands if x.startswith("RC1,")]
        self.assertEqual(verbs,["TUNE?"])
    def test_stale_queued_tmq_is_skipped_when_newer_status_is_in_same_chunk(self):
        fake=FakeTransport()
        fake.seq=893;fake.tick=89210;stale=fake._tmq()
        fake.seq=1464;fake.tick=146310;live=fake._tmq();current=fake._tmq()
        fake.queue=[stale+live+current]
        d=self.live(fake)
        d._tmq()
        token=d._write("TUNE?")
        self.assertGreaterEqual(token[0],1469)
        self.assertGreater(token[1],146510)
        self.assertTrue(any('"kind": "stale_queued_tmq_skipped"' in line for line in d.log_dir.joinpath("events.jsonl").read_text().splitlines()))
    def test_same_time_old_frame_burst_then_reset_waits_for_live_stream(self):
        fake=FakeTransport()
        fake.seq=461;fake.tick=46010;stale_burst=b"".join(fake._tmq() for _ in range(5))
        fake.seq=364;fake.tick=36310;reset_frame=fake._tmq()
        fake.queue=[stale_burst,reset_frame]
        d=self.live(fake)
        d._tmq()
        token=d._write("TUNE?")
        self.assertGreaterEqual(token[0],369)
        self.assertGreaterEqual(token[1],36810)
        self.assertLess(token[0],466)
    def test_initial_heading_warmup_sends_no_command_until_valid(self):
        fake=FakeTransport(invalid_frames=1);d=self.live(fake)
        result=mod.Sweep(d).run("cw",((2000,100),))
        self.assertEqual(result["results"][0]["status"],"complete")
        self.assertTrue(any('"kind": "heading_source_warmup"' in line for line in d.log_dir.joinpath("events.jsonl").read_text().splitlines()))
    def test_fake_transport_wrong_profile_stops_before_arm(self):
        fake=FakeTransport(bad_profile=True);d=self.live(fake)
        result=mod.Sweep(d).run("cw",((2000,100),(2250,200)))
        self.assertEqual(result["results"][0]["status"],"readback_mismatch")
        self.assertFalse(any(x.endswith(",ARM,") for x in fake.commands if x.startswith("RC1,")))
        self.assertFalse(any(x.endswith(",TUNE2250,") for x in fake.commands if x.startswith("RC1,")))
    def test_start_accepted_before_write_error_stops_without_retry(self):
        fake=StartAcceptedWriteError();d=self.live(fake)
        result=mod.Sweep(d).run("cw",((2000,100),(2250,200)))
        self.assertEqual(len(result["results"]),1)
        first=result["results"][0]
        self.assertEqual(first["kp_milli"],2000)
        self.assertEqual(first["status"],"lock_or_terminal_evidence_missing")
        self.assertEqual(first["evidence"]["error"],"START accepted before write failure")
        self.assertEqual(fake.active,0)
        self.assertTrue(result["results"][0]["evidence"]["stop_confirmed"])
        verbs=[x.split(",")[3] for x in fake.commands if x.startswith("RC1,")]
        self.assertIn("STOP",verbs)
        self.assertEqual(verbs.count("START"),1)
        self.assertNotIn("REARM",verbs);self.assertNotIn("TUNE2250",verbs)
    def test_fake_transport_serial_loss_stops_sweep_without_rearm(self):
        fake=FakeTransport(serial_loss=True);d=self.live(fake)
        result=mod.Sweep(d).run("cw",((2000,100),(2250,200)))
        self.assertEqual(result["results"][0]["status"],"lock_or_terminal_evidence_missing")
        verbs=[x.split(",")[3] for x in fake.commands if x.startswith("RC1,")]
        self.assertIn("STOP",verbs);self.assertNotIn("REARM",verbs);self.assertNotIn("TUNE2250",verbs)
    def test_fake_transport_missing_stop_mask_never_rearms(self):
        fake=FakeTransport(missing_stop=True);d=self.live(fake,timeout=.45)
        result=mod.Sweep(d).run("cw",((2000,100),(2250,200)))
        self.assertNotEqual(result["results"][0]["status"],"complete")
        verbs=[x.split(",")[3] for x in fake.commands if x.startswith("RC1,")]
        self.assertIn("STOP",verbs);self.assertNotIn("REARM",verbs);self.assertNotIn("TUNE2250",verbs)
        self.assertFalse(result["results"][0]["evidence"]["stop_confirmed"])
    def test_stop_confirmation_accepts_firmware_abort_and_fault_phases(self):
        stopped={"remote_state":3,"backend_active":0,"stop_mask":15,
                 "rpm1":0,"rpm2":0,"rpm3":0,"rpm4":0}
        for phase in (3,4,5):
            self.assertTrue(mod.SerialDriver._software_stop_confirmed({**stopped,"phase":phase}))
        for phase in (0,2,6):
            self.assertFalse(mod.SerialDriver._software_stop_confirmed({**stopped,"phase":phase}))
    def test_stop_confirmation_is_bound_to_this_start_and_newer_tmq(self):
        d=self.live(FakeTransport())
        d.start_token=(2000,1000);d.stop_request_status=(80,8000)
        stopped={"remote_state":3,"phase":5,"backend_active":0,"stop_mask":15,
                 "rpm1":0,"rpm2":0,"rpm3":0,"rpm4":0,
                 "token_seq":2000,"token_tick":1000,"seq":81,"tick_ms":8100}
        self.assertTrue(d._stop_confirmation_is_current(stopped))
        self.assertFalse(d._stop_confirmation_is_current({**stopped,"token_tick":900}))
        self.assertFalse(d._stop_confirmation_is_current({**stopped,"seq":80,"tick_ms":8000}))
        self.assertFalse(d._stop_confirmation_is_current({**stopped,"seq":81,"tick_ms":8000}))
    def test_duplicate_running_tmq_fails_and_waits_for_stop_confirmation(self):
        fake=DuplicateRunningFrameTransport();d=self.live(fake)
        result=mod.Sweep(d).run("cw",((2000,100),))
        evidence=result["results"][0]["evidence"]
        self.assertEqual(result["results"][0]["status"],"lock_or_terminal_evidence_missing")
        self.assertIn("discontinuity",evidence["error"])
        self.assertTrue(evidence["stop_confirmed"])
        stop_event=next(line for line in d.log_dir.joinpath("events.jsonl").read_text().splitlines() if '"kind": "stop_confirmed"' in line)
        self.assertIn('"phase": 5',stop_event)
    def test_keyboard_interrupt_sends_stop_and_confirms(self):
        fake=InterruptDuringRunTransport();d=self.live(fake)
        with self.assertRaises(KeyboardInterrupt):
            d.run_once(21,2000,100)
        verbs=[x.split(",")[3] for x in fake.commands if x.startswith("RC1,")]
        self.assertIn("STOP",verbs)
        self.assertTrue(any('"kind": "stop_confirmed"' in line for line in d.log_dir.joinpath("events.jsonl").read_text().splitlines()))
    def test_fake_transport_tq_and_later_tmq_in_same_chunk(self):
        fake=FakeTransport();fake.coalesce_tq_tmq=True;d=self.live(fake)
        result=mod.Sweep(d).run("cw",((2000,100),))
        self.assertEqual(result["results"][0]["status"],"complete")
    def test_crc_frame_helpers_and_schema(self):
        self.assertTrue(mod.rc1(10,100,"TUNED0100").endswith(b"\n"))
        import binascii
        prefix=b"TQ1,TURN90PD2,3,0,0,3,1,172,1,21,2000,2000,100,100,9,800,11,2,3,"
        frame=prefix+f"{binascii.crc_hqx(prefix,0xFFFF):04X}".encode()
        rec=mod.parse_tq1(frame)
        self.assertTrue(mod.valid_readback(rec,"cw",(2000,100)))
        self.assertFalse(mod.valid_readback(rec,"ccw",(2000,100)))
    def test_two_successful_bounded_candidates(self):
        d=FakeDriver();r=mod.Sweep(d).run("cw",((2000,100),(2250,200)))
        self.assertIsNone(r["best_in_this_batch_only"])
        self.assertEqual([x["status"] for x in r["results"]],["target_missed","target_missed"])
        self.assertEqual([c[0] for c in d.calls],["set","get","run","rearm","set","get","run","rearm"])
    def test_target_met_candidate_is_the_only_recommended_result(self):
        d=FakeDriver()
        original=d.run_once
        def on_target(plan,kp,kd):
            r=original(plan,kp,kd);r["motion_target_met"]=True;return r
        d.run_once=on_target
        result=mod.Sweep(d).run("cw",((2000,100),))
        self.assertEqual(result["results"][0]["status"],"complete")
        self.assertEqual(result["best_in_this_batch_only"]["kp_milli"],2000)
    def test_set_changes_staged_without_changing_locked(self):
        d=FakeDriver();d.set(2250,500);read=d.readback()
        self.assertEqual((read["staged_milli"],read["staged_d_milli"]),(2250,500))
        self.assertEqual((read["locked_milli"],read["locked_d_milli"]),(2000,100))
    def test_locked_parameter_mismatch_prevents_rearm(self):
        d=FakeDriver();d.lock_mismatch=True
        r=mod.Sweep(d).run("cw",((2000,100),(2250,200)))
        self.assertEqual(r["results"][0]["status"],"lock_or_terminal_evidence_missing")
        self.assertNotIn(("rearm",),d.calls);self.assertNotIn(("set",2250),d.calls)
    def test_set_failure_stops_sweep(self):
        d=FakeDriver("set");r=mod.Sweep(d).run("cw",((2000,100),(2250,200)))
        self.assertEqual(len(r["results"]),1);self.assertEqual(r["results"][0]["status"],"set_failed")
    def test_readback_mismatch_stops_before_start(self):
        d=FakeDriver(mismatch=True);r=mod.Sweep(d).run("cw",((2000,100),(2250,200)))
        self.assertFalse(any(c[0]=="run" for c in d.calls));self.assertEqual(r["results"][0]["status"],"readback_mismatch")
    def test_run_or_rearm_failure_stops_before_next_candidate(self):
        for fail,status in (("run","run_failed"),("rearm","rearm_failed")):
            d=FakeDriver(fail);r=mod.Sweep(d).run("cw",((2000,100),(2250,200)))
            self.assertEqual(r["results"][0]["status"],status)
            self.assertNotIn(("set",2250),d.calls)
    def test_missing_terminal_stop_evidence_prevents_rearm(self):
        for key,value in (("stop_mask",7),("trip",1),("cause",1)):
            d=FakeDriver(); original=d.run_once
            def incomplete(plan,kp,kd,key=key,value=value):
                r=original(plan,kp,kd);r[key]=value;return r
            d.run_once=incomplete
            r=mod.Sweep(d).run("cw",((2000,100),(2250,200)))
            self.assertEqual(r["results"][0]["status"],"lock_or_terminal_evidence_missing")
            self.assertNotIn(("rearm",),d.calls);self.assertNotIn(("set",2250),d.calls)
    def test_reject_unbounded_candidate(self):
        with self.assertRaises(ValueError):mod.Sweep(FakeDriver()).run("cw",((2000,100),(3000,700),(3250,900)))
        with self.assertRaises(ValueError):mod.Sweep(FakeDriver()).run("cw",((2000,100),(2000,100)))
    def test_reject_bad_tq_crc(self):
        with self.assertRaises(ValueError):mod.parse_tq1(b"TQ1,TURN90PD2,3,82,1,21,2000,2000,100,100,9,800,11,2,3,0000")

if __name__=="__main__":unittest.main()
