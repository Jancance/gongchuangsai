"""Bounded turn-only terminal PD sweep. Defaults to dry-run; live serial needs --execute and --port."""
import argparse
from collections import deque
from datetime import datetime
import json
from pathlib import Path
import binascii
import sys
import time

P_CANDIDATES = (2000, 2250, 2500, 2750, 3000)
D_CANDIDATES = (0, 100, 200, 300, 500, 700, 1000)
CANDIDATES = tuple((kp, kd) for kp in P_CANDIDATES for kd in D_CANDIDATES)
PLANS = {"cw": 21, "ccw": 20}
IDENTITY = "TURN90PD2"
SEQUENTIAL_P_IDENTITY = "TURN90PSEQ200"
SEQUENTIAL_P_SETTLE_300_IDENTITY = "TURN90PSEQ300"
SEQUENTIAL_P_CCW_IDENTITY = "TURN90PSEQCCW"
SEQUENTIAL_P_CCW_TUNE_IDENTITY = "TURN90PCCWTUNE"
SEQUENTIAL_P_CCW_LIMITS_210_IDENTITY = "TURN90PCCW210"
SEQUENTIAL_P_CCW_TUNE_GAINS = (2400, 2430, 2450)
SEQUENTIAL_P_CCW_LIMITS_210_IDENTITIES = {2450: SEQUENTIAL_P_CCW_LIMITS_210_IDENTITY, 2480: "TURN90PCCW248", 2500: "TURN90PCCW250"}
SEQUENTIAL_P_CCW_PROFILES = (SEQUENTIAL_P_CCW_IDENTITY, SEQUENTIAL_P_CCW_TUNE_IDENTITY, *SEQUENTIAL_P_CCW_LIMITS_210_IDENTITIES.values())
SEQUENTIAL_P_IDENTITIES = {2400: SEQUENTIAL_P_IDENTITY, 2500: "TURN90PSEQ25"}
SEQUENTIAL_P_PROFILES = {identity: ((gain, 0),) for gain, identity in SEQUENTIAL_P_IDENTITIES.items()}
SEQUENTIAL_P_PROFILES[SEQUENTIAL_P_SETTLE_300_IDENTITY] = ((2400, 0),)
SEQUENTIAL_P_PROFILES[SEQUENTIAL_P_CCW_IDENTITY] = ((2400, 0),)
SEQUENTIAL_P_PROFILES[SEQUENTIAL_P_CCW_TUNE_IDENTITY] = tuple((gain, 0) for gain in SEQUENTIAL_P_CCW_TUNE_GAINS)
for gain_limit, firmware_identity in SEQUENTIAL_P_CCW_LIMITS_210_IDENTITIES.items():
    SEQUENTIAL_P_PROFILES[firmware_identity] = tuple(
        (gain, 0) for gain in (2400, 2430, *SEQUENTIAL_P_CCW_LIMITS_210_IDENTITIES) if gain <= gain_limit)
FRESH_SEQ_DELTA_MAX = 5
FRESH_TICK_DELTA_MAX_MS = 500
FRESH_STREAM_FRAME_COUNT = 5
FRESH_STREAM_STABILITY_S = 0.4
TURN_MOTION_TARGET_MS = 750
STOP_CONFIRM_TIMEOUT_S = 1.0


def rc1(seq, tick, verb):
    prefix = f"RC1,{seq},{tick},{verb},".encode("ascii")
    return prefix + f"{binascii.crc_hqx(prefix, 0xFFFF):04X}\n".encode("ascii")


def parse_tq1(line, identity=IDENTITY):
    line = line.rstrip(b"\r\n")
    prefix, comma, crc_text = line.rpartition(b",")
    if not comma or len(crc_text) != 4 or binascii.crc_hqx(prefix + b",", 0xFFFF) != int(crc_text, 16):
        raise ValueError("TQ1 CRC")
    fields = prefix.decode("ascii").split(",")
    if len(fields) != 19 or fields[:2] != ["TQ1", identity]:
        raise ValueError("TQ1 schema or identity")
    keys = ("field_mode", "integrated_enable", "stage1_enable", "test_mode", "turn90_active",
            "max_rpm", "rpm_to_raw", "plan", "staged_milli", "locked_milli",
            "staged_d_milli", "locked_d_milli", "tmq_seq", "tmq_tick", "backend_session", "remote_state", "combined_state")
    return {"identity": fields[1], **dict(zip(keys, map(int, fields[2:])))}


def valid_readback(record, direction, candidate, identity=IDENTITY):
    kp_milli, kd_milli = candidate
    sequential_p = SEQUENTIAL_P_PROFILES.get(identity)
    allowed_direction = "ccw" if identity in SEQUENTIAL_P_CCW_PROFILES else "cw"
    if sequential_p and (direction != allowed_direction or candidate not in sequential_p):
        return False
    max_rpm = 210 if identity in SEQUENTIAL_P_CCW_LIMITS_210_IDENTITIES.values() else (200 if sequential_p else 172)
    return (record["identity"] == identity and record["field_mode"] == 3 and
            record["integrated_enable"] == 0 and record["stage1_enable"] == 0 and
            record["test_mode"] == 3 and record["turn90_active"] == 1 and
            record["max_rpm"] == max_rpm and record["rpm_to_raw"] == 1 and
            record["plan"] == PLANS[direction] and record["staged_milli"] == kp_milli and
            record["staged_d_milli"] == kd_milli)


def valid_profile_readback(record, direction, identity=IDENTITY):
    kp = record["staged_milli"]
    kd = record["staged_d_milli"]
    locked_p, locked_d = record["locked_milli"], record["locked_d_milli"]
    sequential_p = SEQUENTIAL_P_PROFILES.get(identity)
    locked_valid = ((locked_p, locked_d) in sequential_p if sequential_p else
                    2000 <= locked_p <= 3000 and 0 <= locked_d <= 1000)
    return (valid_readback(record, direction, (kp, kd), identity) and locked_valid and
            record["remote_state"] == 0 and record["combined_state"] == 0)


def _tick_delta(later, earlier):
    return (int(later)-int(earlier)) & 0xFFFFFFFF


class TurnMotionTiming:
    """Measure yaw-motion onset through a settled target, excluding power-up latency."""
    def __init__(self):
        self.first_active_tick = None
        self.initial_yaw_mdeg = None
        self.motion_start_tick = None
        self.target_tick = None
        self.stable_tick = None
        self.stable_samples = 0
        self.peak_abs_rate_dps = 0.0
        self.last_seq = None
        self.last_tick = None

    def feed(self, record):
        if self.last_seq is not None:
            seq_delta = (record["seq"]-self.last_seq) & 0xFFFFFFFF
            tick_delta = _tick_delta(record["tick_ms"], self.last_tick)
            if not (0 < seq_delta <= FRESH_SEQ_DELTA_MAX and
                    0 < tick_delta < FRESH_TICK_DELTA_MAX_MS):
                raise RuntimeError("TMQ sequence/tick did not advance during motion")
        self.last_seq = record["seq"]
        self.last_tick = record["tick_ms"]
        if (self.first_active_tick is None and record["phase"] == 2 and
                record["remote_state"] == 2 and record.get("sequence_state") == 1):
            self.first_active_tick = record["tick_ms"]
            self.initial_yaw_mdeg = record["yaw_mdeg"]
        if self.initial_yaw_mdeg is None:
            return
        delta = ((record["yaw_mdeg"]-self.initial_yaw_mdeg+180000) % 360000)-180000
        if self.motion_start_tick is None and abs(delta) >= 500:
            self.motion_start_tick = record["tick_ms"]
        if self.motion_start_tick is None:
            return
        self.peak_abs_rate_dps = max(self.peak_abs_rate_dps, abs(record["rate_mdps"])/1000.0)
        if abs(record["error_mdeg"]) <= 1000 and abs(record["rate_mdps"]) <= 3000:
            if self.target_tick is None:
                self.target_tick = record["tick_ms"]
            self.stable_samples += 1
            if self.stable_samples >= 3 and self.stable_tick is None:
                self.stable_tick = record["tick_ms"]
        else:
            self.stable_samples = 0

    def finish(self, terminal_tick):
        if self.motion_start_tick is None:
            return {"motion_start_tick": None, "motion_stable_tick": None,
                    "motion_start_delay_ms": None, "motion_to_target_ms": None,
                    "motion_to_stable_ms": None, "motion_to_terminal_ms": None,
                    "motion_target_ms": TURN_MOTION_TARGET_MS, "motion_target_met": False,
                    "peak_abs_rate_dps": self.peak_abs_rate_dps}
        return {"motion_start_tick": self.motion_start_tick,
                "motion_stable_tick": self.stable_tick,
                "motion_start_delay_ms": _tick_delta(self.motion_start_tick, self.first_active_tick),
                "motion_to_target_ms": (_tick_delta(self.target_tick, self.motion_start_tick)
                                         if self.target_tick is not None else None),
                "motion_to_stable_ms": (_tick_delta(self.stable_tick, self.motion_start_tick)
                                         if self.stable_tick is not None else None),
                "motion_to_terminal_ms": _tick_delta(terminal_tick, self.motion_start_tick),
                "motion_target_ms": TURN_MOTION_TARGET_MS,
                "motion_target_met": (self.target_tick is not None and
                    _tick_delta(self.target_tick, self.motion_start_tick) <= TURN_MOTION_TARGET_MS),
                "peak_abs_rate_dps": self.peak_abs_rate_dps}


class Sweep:
    """One candidate per direction; stops on first failed transaction.

    A live adapter's run_once(plan, candidate) must return TQ1 lock confirmation
    and terminal evidence: backend DONE/result1/inactive, STOP mask15, four
    cached wheel feedbacks all zero, and trip/cause zero. It must not return
    complete from TMQ completion flags alone.
    """
    def __init__(self, driver, identity=IDENTITY):
        self.driver = driver
        self.identity = identity

    def run(self, direction, candidates=CANDIDATES):
        sequential_p = SEQUENTIAL_P_PROFILES.get(self.identity)
        approved = sequential_p or CANDIDATES
        allowed_direction = "ccw" if self.identity in SEQUENTIAL_P_CCW_PROFILES else "cw"
        if (direction not in PLANS or (sequential_p and direction != allowed_direction) or
                len(candidates) > len(approved) or len(set(candidates)) != len(candidates)):
            raise ValueError("sweep bound")
        out = []
        for candidate in candidates:
            if candidate not in approved:
                raise ValueError("candidate outside approved bounded set")
            kp_milli, kd_milli = candidate
            if not self.driver.set(kp_milli, kd_milli):
                out.append({"kp_milli": kp_milli, "kd_milli": kd_milli, "status": "set_failed"})
                break
            try:
                readback = self.driver.readback()
            except Exception as exc:
                out.append({"kp_milli": kp_milli, "kd_milli": kd_milli, "status": "readback_failed", "error": str(exc)})
                break
            if not valid_readback(readback, direction, candidate, self.identity):
                out.append({"kp_milli": kp_milli, "kd_milli": kd_milli, "status": "readback_mismatch"})
                break
            result = self.driver.run_once(PLANS[direction], kp_milli, kd_milli)
            locked = (result.get("parameter_locked") is True and
                      result.get("identity") == self.identity and
                      result.get("field_mode") == 3 and result.get("plan") == PLANS[direction] and
                      result.get("locked_milli") == kp_milli and
                      result.get("locked_d_milli") == kd_milli)
            terminal = (result.get("backend_state") == 9 and result.get("backend_result") == 1 and
                        result.get("backend_active") == 0 and result.get("stop_mask") == 15 and
                        result.get("feedback_rpm") == [0, 0, 0, 0] and
                        result.get("trip") == 0 and result.get("cause") == 0)
            if not locked or not terminal:
                out.append({"kp_milli": kp_milli, "kd_milli": kd_milli, "status": "lock_or_terminal_evidence_missing", "evidence": result})
                break
            if result.get("complete") is not True:
                out.append({"kp_milli": kp_milli, "kd_milli": kd_milli, "status": "run_failed", "evidence": result})
                break
            if result.get("motion_to_target_ms") is None:
                out.append({"kp_milli": kp_milli, "kd_milli": kd_milli, "status": "motion_measurement_missing", "evidence": result})
                break
            if not self.driver.rearm():
                out.append({"kp_milli": kp_milli, "kd_milli": kd_milli, "status": "rearm_failed"})
                break
            status = "complete" if result.get("motion_target_met") is True else "target_missed"
            out.append({"kp_milli": kp_milli, "kd_milli": kd_milli, "status": status, **result})
        passing = [r for r in out if r["status"] == "complete"]
        if passing:
            best = min(passing, key=lambda r: (r.get("motion_to_target_ms", float("inf")), r.get("motion_to_stable_ms", float("inf")), abs(r.get("final_error_mdeg", 2**31))))
            return {"direction": direction, "runs_per_candidate": 1, "candidate_limit": len(candidates),
                    "results": out, "best_in_this_batch_only": {"kp_milli":best["kp_milli"],"kd_milli":best["kd_milli"],"motion_to_target_ms":best["motion_to_target_ms"],"motion_to_stable_ms":best["motion_to_stable_ms"],"motion_to_terminal_ms":best["motion_to_terminal_ms"],"motion_target_met":best["motion_target_met"]}}
        return {"direction": direction, "runs_per_candidate": 1, "candidate_limit": len(candidates),
                "results": out, "best_in_this_batch_only": None}


class SerialDriver:
    """Explicit WindowsSerial adapter. Construct only after both live CLI flags pass."""
    def __init__(self, port, log_dir, direction, transport=None, run_timeout_s=22.0, identity=IDENTITY):
        sys.path.insert(0, str(Path(__file__).resolve().parent))
        from p1_serial_motion import WindowsSerial, parse_telemetry
        self.parse_telemetry = parse_telemetry
        self.direction = direction
        self.identity = identity
        self.plan = PLANS[direction]
        self.log_dir = Path(log_dir) / datetime.now().strftime("turn-tune-%Y%m%d-%H%M%S-%f")
        self.log_dir.mkdir(parents=True, exist_ok=False)
        self.rx = (self.log_dir / "rx.raw").open("ab")
        self.tx = (self.log_dir / "tx.raw").open("ab")
        self.log = (self.log_dir / "events.jsonl").open("a", encoding="utf-8")
        try:
            self.serial = transport if transport is not None else WindowsSerial(port)
        except Exception:
            self.rx.close(); self.tx.close(); self.log.close()
            raise
        self.pending = b""
        self.events = deque()
        self.latest = None
        self.latest_at = 0.0
        self.tmq_stream_synced = False
        self.tmq_stream_streak = 0
        self.tmq_stream_since = None
        self.initial_rejected = None
        self.start_token = None
        self.started_at = 0.0
        self.last_keep = 0.0
        self.selected_plan = None
        self.started = False
        self.stopped = False
        self.run_completed = False
        self.stop_request_status = None
        self.run_timeout_s = run_timeout_s
        self.live_console = transport is None

    def close(self):
        try: self.serial.close()
        finally:
            self.rx.close(); self.tx.close(); self.log.close()

    def event(self, kind, **fields):
        self.log.write(json.dumps({"host_monotonic": time.monotonic(), "kind": kind, **fields}) + "\n")
        self.log.flush()

    def _next_event(self, timeout):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if self.events: return self.events.popleft()
            chunk = self.serial.read()
            now = time.monotonic()
            if chunk:
                self.rx.write(chunk); self.rx.flush(); self.pending += chunk
                self.event("rx_chunk", hex=chunk.hex())
                if len(self.pending) > 4096: raise RuntimeError("unterminated UART line")
            while b"\n" in self.pending:
                line, self.pending = self.pending.split(b"\n", 1)
                self.event("rx_line", ascii=line.decode("ascii", errors="replace"))
                try:
                    record = self.parse_telemetry(line)
                except (ValueError, UnicodeError) as exc:
                    self.event("parse_error", error=str(exc))
                    continue
                if record is not None:
                    contiguous = True
                    if self.latest is not None:
                        seq_delta = (record["seq"] - self.latest["seq"]) & 0xFFFFFFFF
                        tick_delta = (record["tick_ms"] - self.latest["tick_ms"]) & 0xFFFFFFFF
                        contiguous = (0 < seq_delta <= FRESH_SEQ_DELTA_MAX and
                                      0 < tick_delta < FRESH_TICK_DELTA_MAX_MS)
                        if contiguous:
                            self.tmq_stream_streak = min(FRESH_STREAM_FRAME_COUNT,
                                                          self.tmq_stream_streak + 1)
                        else:
                            contiguous = False
                            self.tmq_stream_streak = 1
                            self.tmq_stream_since = now
                            self.event("tmq_discontinuity", previous_seq=self.latest["seq"],
                                       previous_tick=self.latest["tick_ms"], seq=record["seq"],
                                       tick_ms=record["tick_ms"], seq_delta=seq_delta,
                                       tick_delta=tick_delta)
                            if self.started and not self.stopped:
                                raise RuntimeError("TMQ sequence/tick discontinuity during motion")
                    else:
                        contiguous = False
                        self.tmq_stream_streak = 1
                        self.tmq_stream_since = now
                    record["_stream_contiguous"] = contiguous
                    self.tmq_stream_synced = (
                        self.tmq_stream_streak >= FRESH_STREAM_FRAME_COUNT and
                        self.tmq_stream_since is not None and
                        now - self.tmq_stream_since >= FRESH_STREAM_STABILITY_S)
                    self.latest, self.latest_at = record, now
                    self.event("telemetry", record=record)
                    self.events.append(("TMQ", record))
                    continue
                if line.startswith(b"TQ1,"):
                    self.events.append(("TQ1", parse_tq1(line, self.identity)))
            if self.pending and len(self.pending) > 4096:
                raise RuntimeError("unterminated UART line")
        raise TimeoutError("serial response timeout")

    def _healthy(self, r):
        faults = ("trip", "can_fault", "rtos_fault", "safety_fault", "backend_cause",
                  "can_guard_cause", "link_lost")
        return (r.get("source_valid") == 1 and r.get("angle_age_ms", 1000) < 100 and
                r.get("rate_age_ms", 1000) < 100 and
                not any(r.get(k, 0) for k in faults) and r.get("remote_result", 0) < 4)

    @staticmethod
    def _idle(r):
        return (r["phase"] == 0 and r["backend_active"] == 0 and r["backend_result"] == 0 and
                r["vm_request"] == 0 and r["pe2_active"] == 0 and r["remote_state"] == 0 and
                all(r[f"rpm{i}"] == 0 for i in range(1,5)))

    def _tmq(self, timeout=1.0, allow_heading_warmup=False, allow_stopped_fault=False):
        deadline = time.monotonic() + timeout
        while True:
            left = deadline - time.monotonic()
            if left <= 0: raise TimeoutError("TMQ timeout")
            kind, record = self._next_event(left)
            if kind == "TMQ":
                if record is not self.latest:
                    self.event("stale_queued_tmq_skipped", seq=record["seq"],
                               latest_seq=self.latest["seq"] if self.latest else None)
                    continue
                if self.started and not self.stopped and not record.get("_stream_contiguous", False):
                    raise RuntimeError("TMQ sequence/tick discontinuity during motion")
                if self.initial_rejected is None: self.initial_rejected = record["remote_rejected"]
                elif record["remote_rejected"] != self.initial_rejected:
                    raise RuntimeError("remote command rejected")
                if not self._healthy(record):
                    if allow_stopped_fault and self._software_stop_confirmed(record):
                        return record
                    remote_result = record.get("remote_result", 0)
                    if remote_result in (4, 5, 6, 9):
                        raise RuntimeError(f"device protocol rejection: remote_result={remote_result}, "
                                           f"remote_rejected={record['remote_rejected']}")
                    faults = ("trip", "can_fault", "rtos_fault", "safety_fault", "backend_cause",
                              "can_guard_cause", "link_lost")
                    warming = (allow_heading_warmup and record.get("source_valid") == 0 and
                               remote_result < 4 and
                               not any(record.get(k, 0) for k in faults))
                    if warming:
                        self.event("heading_source_warmup", seq=record["seq"],
                                   angle_age_ms=record.get("angle_age_ms"),
                                   rate_age_ms=record.get("rate_age_ms"))
                        continue
                    raise RuntimeError("telemetry fault or stale heading")
                return record
            if self.started: self._keep_if_due()

    def _fresh_token(self):
        deadline = time.monotonic() + 2.0
        while (self.latest is None or not self.tmq_stream_synced or
               time.monotonic() - self.latest_at >= 0.5):
            left = deadline - time.monotonic()
            if left <= 0:
                raise TimeoutError("could not synchronize fresh TMQ stream")
            self._tmq(min(1.0, left))
        return (self.latest["seq"], self.latest["tick_ms"])

    def _write(self, verb, token=None):
        if token is None: token = self._fresh_token()
        packet = rc1(token[0], token[1], verb)
        self.tx.write(packet); self.tx.flush()
        self.event("tx_attempt", verb=verb, token=list(token), ascii=packet.decode("ascii").strip())
        self.serial.write(packet)
        self.event("tx_written", verb=verb, token=list(token))
        if self.live_console and verb not in ("KEEP",): print(verb, token, flush=True)
        return token

    def _select_plan(self):
        if self.selected_plan == self.plan: return True
        if self.latest is None: self._tmq(5.0, allow_heading_warmup=True)
        if not self._idle(self.latest): return False
        before = self.latest["remote_rejected"] if self.latest else None
        self._write(f"PLAN{self.plan}")
        r = self._tmq(1.0)
        if r["debug_plan_id"] != self.plan or (before is not None and r["remote_rejected"] != before):
            return False
        self.selected_plan = self.plan
        return True

    def set(self, kp_milli, kd_milli):
        try:
            if not self._select_plan(): return False
            before = self.latest["remote_rejected"]
            self._write(f"TUNE{kp_milli:04d}")
            r = self._tmq(1.0)
            if r["remote_rejected"] != before: return False
            self._write(f"TUNED{kd_milli:04d}")
            r = self._tmq(1.0)
            return r["remote_rejected"] == before
        except (OSError, TimeoutError, RuntimeError) as exc:
            self.event("set_failed", error=str(exc)); return False

    def readback(self):
        rejected_before = self.latest["remote_rejected"] if self.latest else None
        self._write("TUNE?")
        deadline = time.monotonic() + 1.0
        while True:
            left = deadline-time.monotonic()
            if left <= 0: raise TimeoutError("TQ1 timeout")
            kind, record = self._next_event(left)
            if self.started: self._keep_if_due()
            if (kind == "TMQ" and record is self.latest and rejected_before is not None and
                    record["remote_rejected"] != rejected_before):
                raise RuntimeError("remote command rejected")
            if kind == "TQ1":
                seq_gap = (self.latest["seq"] - record["tmq_seq"]) & 0xFFFFFFFF
                tick_age = (self.latest["tick_ms"] - record["tmq_tick"]) & 0xFFFFFFFF
                if (seq_gap > 5 or seq_gap >= 0x80000000 or tick_age >= 500 or
                        tick_age >= 0x80000000):
                    raise RuntimeError("TQ1 is not tied to latest TMQ token")
                self._tmq(0.5) # TQ1 does not refresh TMQ freshness; wait for the next real status frame.
                return record

    def preflight(self, direction):
        if direction not in PLANS: raise ValueError("invalid direction")
        if self.latest is None:
            self._tmq(5.0, allow_heading_warmup=True)
        self._fresh_token()
        if not self._idle(self.latest): raise RuntimeError("not idle before tune preflight")
        record = self.readback()
        if not valid_profile_readback(record, direction, self.identity):
            raise RuntimeError("initial profile readback mismatch")
        return record

    def _keep_if_due(self):
        now = time.monotonic()
        if self.started and not self.stopped and now - self.last_keep >= 0.2:
            self._write("KEEP", self.start_token)
            self.last_keep = now

    def _query_locked(self, kp_milli, kd_milli):
        record = self.readback()
        seq_gap = (self.latest["seq"] - record["tmq_seq"]) & 0xFFFFFFFF
        tick_age = (self.latest["tick_ms"] - record["tmq_tick"]) & 0xFFFFFFFF
        if (not valid_readback(record, self.direction, (kp_milli,kd_milli), self.identity) or
                record["locked_milli"] != kp_milli or record["locked_d_milli"] != kd_milli or record["remote_state"] not in (2, 3) or
                seq_gap > 5 or seq_gap >= 0x80000000 or tick_age >= 500 or tick_age >= 0x80000000):
            raise RuntimeError("locked parameter/profile readback mismatch")
        return record

    def _stop_best_effort(self):
        if self.started and not self.stopped and self.start_token:
            self.stopped = True
            if self.latest:
                self.stop_request_status = (self.latest["seq"], self.latest["tick_ms"])
            try: self._write("STOP", self.start_token)
            except Exception as exc: self.event("stop_write_failed", error=repr(exc))

    @staticmethod
    def _software_stop_confirmed(r):
        return (r.get("remote_state") == 3 and r.get("phase") in (3,4,5) and
                r.get("backend_active") == 0 and r.get("stop_mask") == 15 and
                [r.get(f"rpm{i}") for i in range(1,5)] == [0,0,0,0])

    def _stop_confirmation_is_current(self, r):
        if not self._software_stop_confirmed(r):
            return False
        if self.start_token and (r.get("token_seq"),r.get("token_tick")) != self.start_token:
            return False
        if self.stop_request_status:
            seq_delta = _tick_delta(r["seq"], self.stop_request_status[0])
            tick_delta = _tick_delta(r["tick_ms"], self.stop_request_status[1])
            if (not 0 < seq_delta < 0x80000000 or
                    not 0 < tick_delta <= 2000):
                return False
        return True

    def _confirm_stop(self, timeout=STOP_CONFIRM_TIMEOUT_S):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            try:
                r = self._tmq(min(0.3, deadline-time.monotonic()), allow_stopped_fault=True)
            except (OSError, TimeoutError, RuntimeError, ValueError) as exc:
                self.event("stop_confirmation_wait", error=str(exc))
                continue
            if self._stop_confirmation_is_current(r):
                self.event("stop_confirmed", seq=r["seq"], tick_ms=r["tick_ms"],
                           phase=r["phase"], token_seq=r["token_seq"],token_tick=r["token_tick"],
                           stop_mask=r["stop_mask"],
                           feedback_rpm=[r[f"rpm{i}"] for i in range(1,5)])
                return True
        self.event("stop_confirmation_missing")
        return False

    def run_once(self, plan, kp_milli, kd_milli):
        before = self.latest["remote_rejected"] if self.latest else None
        motion_timing = TurnMotionTiming()
        self.run_completed = False
        try:
            if plan != self.plan or not self._select_plan(): raise RuntimeError("plan selection failed")
            if not self._idle(self.latest):
                raise RuntimeError("not idle before ARM")
            self.start_token = self._write("ARM")
            r = self._tmq(1.5)
            if r["remote_state"] != 1 or (r["token_seq"],r["token_tick"]) != self.start_token:
                raise RuntimeError("ARM token ACK mismatch")
            self.started = True; self.started_at = self.last_keep = time.monotonic()
            self._write("START", self.start_token)
            locked = False
            deadline = self.started_at + self.run_timeout_s
            while time.monotonic() < deadline:
                r = self._tmq(0.25)
                motion_timing.feed(r)
                if r["remote_state"] == 2 and not locked:
                    self._query_locked(kp_milli,kd_milli); locked = True
                terminal = (r["sequence_state"]==3 and r["sequence_completed"]==1 and r["phase"]==3 and
                    r["backend_state"]==9 and r["backend_result"]==1 and r["backend_active"]==0 and
                    r["stop_mask"]==15 and [r[f"rpm{i}"] for i in range(1,5)]==[0,0,0,0] and
                    r["trip"]==0 and r["backend_cause"]==0 and r["remote_state"]==3 and
                    r["remote_result"]==2 and r["debug_plan_id"]==plan)
                if terminal:
                    if not locked: self._query_locked(kp_milli,kd_milli)
                    self.run_completed = True
                    return {"complete":True,"parameter_locked":True,"identity":self.identity,
                        "field_mode":3,"plan":plan,"locked_milli":kp_milli,"locked_d_milli":kd_milli,
                        "backend_state":9,"backend_result":1,"backend_active":0,"stop_mask":15,
                        "feedback_rpm":[0,0,0,0],"trip":0,"cause":0,
                        "duration_ms":round((time.monotonic()-self.started_at)*1000),
                        "final_error_mdeg":r["error_mdeg"], **motion_timing.finish(r["tick_ms"])}
                self._keep_if_due()
            raise TimeoutError("single rotation timeout")
        except (OSError, TimeoutError, RuntimeError, ValueError) as exc:
            self._stop_best_effort()
            stop_confirmed = self._confirm_stop()
            self.event("run_failed", error=str(exc), stop_confirmed=stop_confirmed)
            return {"complete":False,"parameter_locked":False,"identity":self.identity,
                    "field_mode":3,"plan":plan,"locked_milli":None,"locked_d_milli":None,
                    "backend_state":self.latest.get("backend_state") if self.latest else None,
                    "backend_result":self.latest.get("backend_result") if self.latest else None,
                    "backend_active":self.latest.get("backend_active") if self.latest else None,
                    "stop_mask":self.latest.get("stop_mask") if self.latest else None,
                    "feedback_rpm":[self.latest.get(f"rpm{i}") for i in range(1,5)] if self.latest else None,
                    "trip":self.latest.get("trip") if self.latest else None,
                    "cause":self.latest.get("backend_cause") if self.latest else None,
                    "stop_confirmed":stop_confirmed,
                    **motion_timing.finish(self.latest.get("tick_ms",0) if self.latest else 0),"error":str(exc)}
        finally:
            if self.started and not self.run_completed and not self.stopped:
                self._stop_best_effort()
                self._confirm_stop()
            self.started=False

    def rearm(self):
        try:
            self._write("REARM")
            deadline=time.monotonic()+4.0
            while time.monotonic()<deadline:
                r=self._tmq(0.5)
                if (r["remote_state"]==0 and r["phase"]==0 and r["backend_state"]==0 and
                    r["backend_result"]==0 and r["backend_active"]==0 and not r["vm_request"] and
                    not r["pe2_active"] and [r[f"rpm{i}"] for i in range(1,5)]==[0,0,0,0]):
                    self.start_token=None;self.stopped=False
                    return True
            self.event("rearm_timeout");return False
        except (OSError,TimeoutError,RuntimeError,ValueError) as exc:
            self.event("rearm_failed",error=str(exc));return False


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--direction", choices=("cw", "ccw", "both"), default="cw")
    ap.add_argument("--sequential-p", type=int, nargs="?", const=2400, choices=SEQUENTIAL_P_IDENTITIES,
                    help="Clockwise sequential P-only firmware gain in milli-units (default 2400)")
    ap.add_argument("--settle-300", action="store_true", help="Select the direction-specific 300 ms sequential P=2.400 firmware")
    ap.add_argument("--ccw-tune", type=int, choices=(2400, 2430, *SEQUENTIAL_P_CCW_LIMITS_210_IDENTITIES),
                    help="Select one gain on the adjustable counterclockwise 300 ms firmware")
    ap.add_argument("--limits-210", type=int, nargs="?", const=2450, choices=SEQUENTIAL_P_CCW_LIMITS_210_IDENTITIES,
                    help="Select the 210 RPM image by its maximum P in milli-units (default 2450)")
    ap.add_argument("--tune-axis", choices=("p", "d"), default="p")
    ap.add_argument("--fixed-p", type=int, choices=P_CANDIDATES, default=2000)
    ap.add_argument("--fixed-d", type=int, choices=D_CANDIDATES, default=0)
    ap.add_argument("--start-index", type=int, default=0, help="Start at one candidate in the selected axis")
    ap.add_argument("--max-candidates", type=int, choices=range(1, 6), default=1)
    ap.add_argument("--runs-per-candidate", type=int, choices=(1,), default=1)
    ap.add_argument("--execute", action="store_true", help="Open serial only with an explicit --port")
    ap.add_argument("--port", help="Explicit Windows COM port; no default port")
    ap.add_argument("--log-dir", type=Path, default=Path(__file__).resolve().parent / "turn_tune_logs")
    ap.add_argument("--output", type=Path)
    args = ap.parse_args()
    if bool(args.execute) != bool(args.port):
        ap.error("live use requires both --execute and --port; default is dry-run")
    if args.execute and (args.direction == "both" or args.max_candidates != 1):
        ap.error("live use runs exactly one direction and one PD candidate per invocation")
    directions = ("cw", "ccw") if args.direction == "both" else (args.direction,)
    if args.settle_300 and args.sequential_p not in (None, 2400):
        ap.error("--settle-300 uses P=2400")
    sequential_p = 2400 if args.settle_300 else args.sequential_p
    identity = SEQUENTIAL_P_IDENTITIES.get(sequential_p, IDENTITY)
    if args.settle_300:
        identity = SEQUENTIAL_P_CCW_IDENTITY if args.direction == "ccw" else SEQUENTIAL_P_SETTLE_300_IDENTITY
    if args.limits_210 and not args.ccw_tune:
        ap.error("--limits-210 requires --ccw-tune")
    if args.ccw_tune:
        if args.settle_300 or args.sequential_p:
            ap.error("--ccw-tune already selects the adjustable 300 ms firmware")
        sequential_p = args.ccw_tune
        identity = SEQUENTIAL_P_CCW_LIMITS_210_IDENTITIES.get(args.limits_210, SEQUENTIAL_P_CCW_TUNE_IDENTITY)
        if (sequential_p, 0) not in SEQUENTIAL_P_PROFILES[identity]:
            ap.error("Gain unavailable in the selected CCW tuning firmware")
    allowed_direction = "ccw" if identity in SEQUENTIAL_P_CCW_PROFILES else "cw"
    if sequential_p and (args.direction != allowed_direction or args.tune_axis != "p" or args.fixed_d != 0):
        ap.error("Sequential P tuning requires one supported direction and D=0")
    axis_values = P_CANDIDATES if args.tune_axis=="p" else D_CANDIDATES
    if sequential_p:
        axis_values = (sequential_p,)
    if args.start_index < 0 or args.start_index >= len(axis_values):
        ap.error("--start-index is outside the selected tuning axis")
    axis_batch = axis_values[args.start_index:args.start_index+args.max_candidates]
    candidate_pairs = ([(value,args.fixed_d) for value in axis_batch] if args.tune_axis=="p" else
        [(args.fixed_p,value) for value in axis_batch])
    if not args.execute:
        result = {"mode": "dry_run_only", "port_opened": False, "commands_written": False,
            "directions": [{"direction": direction, "plan": PLANS[direction], "tune_axis":args.tune_axis,
                            "candidates_pd_milli": [{"kp":p,"kd":kd} for p,kd in candidate_pairs],
                            "runs_per_candidate": 1} for direction in directions],
            "stop_on_first_set_readback_run_or_rearm_failure": True,
            "ranking": "motion onset to first settled target sample (750 ms target), then 3-sample stable time and final error; tested batch only"}
    else:
        result = {"mode":"explicit_live_request","port":args.port,"results":[]}
        for direction in directions:
            driver = SerialDriver(args.port, args.log_dir, direction, identity=identity)
            try:
                try:
                    driver.preflight(direction)
                    direction_result = Sweep(driver, identity).run(direction, candidate_pairs)
                except (OSError, TimeoutError, RuntimeError, ValueError) as exc:
                    driver.event("preflight_failed", error=str(exc))
                    direction_result = {"direction":direction,"runs_per_candidate":1,
                        "candidate_limit":len(candidate_pairs),
                        "results":[{"kp_milli":candidate_pairs[0][0],
                                    "kd_milli":candidate_pairs[0][1],
                                    "status":"preflight_failed","error":str(exc)}],
                        "best_in_this_batch_only":None}
                result["results"].append(direction_result)
            finally:
                driver.close()
            # A failed candidate ends this direction. Do not automatically retry or
            # carry a failed session into the next direction.
            item=result["results"][-1]
            if item["results"] and item["results"][-1]["status"] not in ("complete",):
                break
    if sequential_p:
        result.update(firmware_identity=identity, max_rpm=210 if args.limits_210 else 200)
    data = json.dumps(result, indent=2)
    if args.output:
        args.output.write_text(data + "\n", encoding="utf-8")
    print(data)


if __name__ == "__main__":
    main()
