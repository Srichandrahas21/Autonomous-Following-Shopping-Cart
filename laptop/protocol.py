"""SC6 transport/state. Standard library only; usable without OpenCV for encoders.

Protocol is new and requires the paired SmartCartController firmware.
"""
from dataclasses import dataclass
import csv
import math
from pathlib import Path
import secrets
import socket
import threading
import time

ESP32_IP = "192.168.4.20"
PORT = 4210
MAX_OBSERVATION_AGE = 0.350
LINK_AGE = 0.5
TOKEN_HOST_MAX_AGE = 0.30  # Leave margin inside the firmware's 450ms token TTL.
# Brief frame problems stop drive without discarding the selected person.
RECOVERY_FRAMES = 3
RECOVERY_SPAN = 0.15
HOLD_LIMIT = 2.0
TARGET_LOST_SECONDS = 2.0
TARGET_GRACE_SECONDS = 0.150
SOFT_RECOVERY_FRAMES = 2


@dataclass(frozen=True)
class Telemetry:
    boot: int; nonce: int; session: int; ack: int
    mode: str; reason: str; calibrated: bool
    distance: float; raw_distance: float
    left_speed: float; right_speed: float; left_target: float; right_target: float
    left_pwm: int; right_pwm: int
    left_ticks: int; right_ticks: int; left_errors: int; right_errors: int
    received: float
    steering: float = 0.0
    turn_ms: int = 0
    turn_idle_ms: int = 0
    boost_wait_left_ms: float = 0.0
    boost_wait_right_ms: float = 0.0
    assist: str = "IDLE"


def decode_telemetry(data, now=None):
    fields = data.decode("ascii").split()
    if len(fields) != 26 or fields[0] != "SC6":
        raise ValueError("Invalid telemetry")
    numbers = [float(x) for x in fields[8:14]]
    if not all(math.isfinite(x) for x in numbers):
        raise ValueError("Nonfinite telemetry")
    result = Telemetry(
        *[int(x) for x in fields[1:5]], fields[5], fields[6], fields[7] == "1",
        *numbers, *[int(x) for x in fields[14:20]],
        time.monotonic() if now is None else now,
        float(fields[20]), int(fields[21]), int(fields[22]),
        float(fields[23]), float(fields[24]), fields[25],
    )
    if not all(math.isfinite(v) for v in (result.steering,result.boost_wait_left_ms,result.boost_wait_right_ms)):
        raise ValueError("Nonfinite diagnostics")
    if result.mode not in {"DISARMED", "FOLLOW", "PAUSE", "FAULT", "TEST"}:
        raise ValueError("Invalid mode")
    return result


def packet(telemetry, session, sequence, frame, command, epoch, offset, age_ms,
           nonce=None, boot=None):
    if not math.isfinite(offset) or not -1 <= offset <= 1:
        raise ValueError("Invalid steering offset")
    nonce = telemetry.nonce if nonce is None else nonce
    boot = telemetry.boot if boot is None else boot
    return (f"CMD {boot} {nonce} {session} {sequence} {frame} {command} "
            f"{epoch} {offset:.5f} {age_ms}\n").encode("ascii")


@dataclass(frozen=True)
class Observation:
    frame_id: int; captured: float; finished: float; nonce: int; boot: int
    epoch: int; target_id: int | None; offset: float | None
    good: bool; reason: str
    confidence: float = 0.0
    visible_ids: tuple = ()


class Shared:
    def __init__(self, calibration=False):
        self.lock = threading.RLock()
        self.mode = "DISARMED"
        self.reason = "Select target; F follows"
        self.selected = None
        self.epoch = 1
        self.must_reselect = False
        self.reset_pending = False
        self.observation = None
        self.telemetry = None
        self.display = None
        self.capture = None
        self.camera_error = "Opening camera"
        self.ui_at = time.monotonic()
        self.calibration = calibration
        self.test_request = None
        self.quit = threading.Event()
        self.hold_since = None
        self.recovery_frames = 0
        self.recovery_started = 0.0
        self.recovery_last = -1
        self.missing_since = None
        self.last_missing_at = 0.0
        self.last_failure = ""
        self.soft_since = None
        self.soft_frames = 0
        self.soft_last = -1
        self.last_good_observation = None

    def state(self, mode, reason):
        # Called while holding self.lock; preserve transitions in the terminal.
        if (self.mode, self.reason) != (mode, reason):
            print(f"[{time.strftime('%H:%M:%S')}] {mode}: {reason}", flush=True)
        self.mode, self.reason = mode, reason

    def hold(self, reason, now=None):
        now = time.monotonic() if now is None else now
        with self.lock:
            if self.mode not in {"ARMED", "RECOVERING", "HOLD"}:
                return
            if self.mode != "HOLD":
                self.hold_since = now
            self.soft_since = None
            self.soft_frames = 0
            self.recovery_frames = 0
            self.recovery_started = 0.0
            self.recovery_last = self.observation.frame_id if self.observation else -1
            self.state("HOLD", reason + " | stopped; waiting for fresh frames")

    def observe(self, observation, now=None):
        now = time.monotonic() if now is None else now
        with self.lock:
            if observation.epoch != self.epoch or observation.target_id != self.selected:
                return
            self.observation = observation
            fresh = now-observation.captured <= MAX_OBSERVATION_AGE
            missing = fresh and not observation.good and observation.reason == "Selected target not detected"
            if missing:
                if self.missing_since is None:
                    self.missing_since = now
                self.last_missing_at = now
            if not observation.good or not fresh:
                previous = self.last_good_observation
                can_soft = (missing and self.mode in {"ARMED","RECOVERING"} and
                            previous is not None and previous.target_id == self.selected and
                            previous.epoch == self.epoch and now-previous.captured <= MAX_OBSERVATION_AGE)
                if can_soft:
                    if self.mode != "RECOVERING":
                        self.soft_since = now
                        self.state("RECOVERING","Brief target miss; controlled slowdown")
                    self.soft_frames = 0
                    self.soft_last = observation.frame_id
                else:
                    self.hold(observation.reason if not observation.good else "Frame too old", now)
                return
            self.missing_since = None
            self.last_good_observation = observation
            if self.mode == "RECOVERING" and observation.frame_id > self.soft_last:
                self.soft_last = observation.frame_id
                self.soft_frames += 1
            if self.mode == "HOLD" and observation.frame_id > self.recovery_last:
                if self.recovery_frames == 0:
                    self.recovery_started = now
                self.recovery_last = observation.frame_id
                self.recovery_frames += 1

    def fail(self, reason):
        with self.lock:
            if self.must_reselect:
                return  # Do not hide the original fault with later STOP messages.
            self.last_failure = reason
            self.soft_since = None
            self.soft_frames = 0
            self.must_reselect = True
            self.state("LOST", reason + " | R: reset/reselect, then F")

    def reset(self):
        with self.lock:
            self.mode = "DISARMED"
            self.selected = None
            self.epoch += 1
            self.observation = None
            self.reset_pending = True
            self.must_reselect = False
            self.reason = "Resetting; select target again"
            self.hold_since = self.missing_since = None
            self.recovery_frames = 0
            self.last_failure = ""
            self.soft_since = None
            self.soft_frames = 0
            self.soft_last = -1
            self.last_good_observation = None

    def arm(self, now=None):
        now = time.monotonic() if now is None else now
        with self.lock:
            t, o = self.telemetry, self.observation
            if self.must_reselect or self.reset_pending:
                if self.must_reselect:
                    self.reason = self.last_failure + " | R: reset/reselect, then F"
                else:
                    self.reason = "Waiting for reset confirmation"
                return False
            if not t or now-t.received > LINK_AGE or not t.calibrated:
                self.reason = "ESP32 offline or calibration not verified in Config.h"
                return False
            if t.ack == 0 or t.reason == "NEW_SESSION":
                self.reason = "Waiting for stopped connection handshake"
                return False
            if t.mode == "FAULT":
                self.fail(t.reason)
                return False
            if (not o or not o.good or o.target_id != self.selected or
                    self.selected is None or o.epoch != self.epoch or
                    now-o.captured > MAX_OBSERVATION_AGE):
                self.reason = "Need a fresh detection of the selected person"
                return False
            if o.boot != t.boot:
                self.reason = "Waiting for a frame from the current ESP32 session"
                return False
            self.hold_since = self.missing_since = None
            self.recovery_frames = 0
            self.soft_since = None
            self.soft_frames = 0
            self.last_good_observation = o
            self.state("ARMED", "Following")
            return True

    def pause(self, reason="Paused; F resumes if target visible"):
        with self.lock:
            if self.must_reselect:
                return
            self.soft_since = None
            self.soft_frames = 0
            self.state("PAUSED", reason)


class Link(threading.Thread):
    def __init__(self, shared, host=ESP32_IP, log_path=None):
        super().__init__(daemon=True, name="cart-network")
        self.shared = shared
        self.host = host
        self.session = secrets.randbits(31) or 1
        self.sequence = 0
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("", 0))
        self.sock.settimeout(0.02)
        self.last_sent_frame = -1
        self.seen_boot = None
        self.last_hello = self.last_idle = 0.0
        self.reset_sent = 0
        self.reset_epoch = -1
        self.reset_stop_sequence = 0
        self.reset_stop_epoch = -1
        self.test_until = 0.0
        self.log_path = Path(log_path) if log_path else None
        self.last_tx_command = None
        self.last_tx_at = 0.0
        self.last_diagnostic_at = float("-inf")
        self.last_diagnostic_state = None
        self.last_motion_observation = None
        self.mismatch_warned = False

    def send(self, command, now, observation=None):
        with self.shared.lock:
            t = self.shared.telemetry
            epoch = self.shared.epoch
        if t is None:
            return
        self.sequence += 1
        age = max(0, int((now-observation.captured)*1000)) if observation else 0
        data = packet(t, self.session, self.sequence,
                      observation.frame_id if observation else 0,
                      command, epoch,
                      observation.offset if observation and observation.offset is not None else 0,
                      age,
                      # Transport freshness uses the newest device token. The
                      # frame's original age, frame ID and boot remain checked.
                      nonce=t.nonce,
                      boot=observation.boot if observation else None)
        self.sock.sendto(data, (self.host, PORT))
        if command == 0:
            with self.shared.lock:
                if self.shared.reset_pending and self.reset_stop_epoch != epoch:
                    self.reset_stop_epoch = epoch
                    self.reset_stop_sequence = self.sequence
                    self.test_until = 0.0
                    self.shared.test_request = None
        if command == 2:
            self.last_motion_observation = observation
        self.last_tx_command = command
        self.last_tx_at = now

    def debug_values(self, now):
        """Extra CSV fields; observation timestamps are never refreshed here."""
        with self.shared.lock:
            s = self.shared
            o, captured = s.observation, s.capture
            return (
                s.selected,
                o.frame_id if o else -1,
                max(0.0, (now-o.captured)*1000) if o else -1.0,
                int(o.good) if o else 0,
                o.offset if o and o.offset is not None else "",
                max(0.0, (now-captured.at)*1000) if captured else -1.0,
                self.last_tx_command if self.last_tx_command is not None else -1,
                self.sequence,
                max(0.0, (now-self.last_tx_at)*1000) if self.last_tx_command is not None else -1.0,
                o.confidence if o else 0.0,
                ",".join(str(x) for x in o.visible_ids) if o else "",
                max(0.0,(now-s.soft_since)*1000) if s.soft_since is not None else 0.0,
            )

    def print_diagnostics(self, now):
        with self.shared.lock:
            s, t = self.shared, self.shared.telemetry
            state = (s.mode, s.reason, t.mode if t else None, t.reason if t else None)
            if now-self.last_diagnostic_at < 0.5 and state == self.last_diagnostic_state:
                return
            self.last_diagnostic_at = now
            self.last_diagnostic_state = state
            values = self.debug_values(now)
            host_mode, host_reason = s.mode, s.reason
        stamp = time.strftime("%H:%M:%S")
        if t is None:
            print(f"[{stamp}] CART host={host_mode} | waiting for ESP32 {self.host} | {host_reason}", flush=True)
            return
        offset = f"{values[4]:+.3f}" if values[4] != "" else "--"
        tx = {0:"STOP",1:"PAUSE",2:"FOLLOW",3:"TEST_L",4:"TEST_R",5:"TEST_BOTH",6:"TEST_KEEP",7:"RESET",8:"BRAKE"}.get(self.last_tx_command,"NONE")
        print(
            f"[{stamp}] CART host={host_mode} esp={t.mode}/{t.reason} "
            f"ID={values[0]} x={offset} steer={t.steering:+.3f} | range raw/filter={t.raw_distance:.2f}/{t.distance:.2f}m "
            f"| speed={t.left_speed:.2f}/{t.right_speed:.2f} "
            f"goal={t.left_target:.2f}/{t.right_target:.2f}m/s PWM={t.left_pwm}/{t.right_pwm} "
            f"| frame={values[1]} age={values[2]:.0f}ms telemetry_age={max(0.0,(now-t.received)*1000):.0f}ms "
            f"tx={tx}#{self.sequence} ack={t.ack} bad_enc={t.left_errors}/{t.right_errors} "
            f"| conf={values[9]:.2f} ids=[{values[10]}] recovery={values[11]:.0f}ms "
            f"turn={t.turn_ms}ms progress_idle={t.turn_idle_ms}ms assist={t.assist} wait={t.boost_wait_left_ms:.0f}/{t.boost_wait_right_ms:.0f}ms "
            f"host_reason={host_reason}",
            flush=True,
        )

    def decision(self, now):
        s = self.shared
        with s.lock:
            t, o, mode = s.telemetry, s.observation, s.mode
            if t is None:
                return None, None
            if now-t.received > LINK_AGE:
                if mode in {"ARMED", "RECOVERING", "HOLD"}: s.fail("Telemetry lost")
                return 0, None
            if s.reset_pending:
                stopped = (self.reset_stop_epoch == s.epoch and
                           self.reset_stop_sequence > 0 and
                           t.ack >= self.reset_stop_sequence and
                           t.left_pwm == 0 and t.right_pwm == 0 and
                           t.mode in {"DISARMED", "FAULT"})
                return (7 if stopped else 0), None
            if s.calibration:
                if s.test_request is not None:
                    command = s.test_request
                    s.test_request = None
                    self.test_until = now+2.2
                    return command, None
                return (6 if now < self.test_until else 0), None
            if mode in {"ARMED", "RECOVERING", "HOLD"}:
                if now-t.received > TOKEN_HOST_MAX_AGE:
                    s.hold("ESP32 update delayed", now)
                    return 0, None
                if (s.missing_since is not None and
                        now-s.missing_since >= TARGET_LOST_SECONDS and
                        now-s.last_missing_at <= MAX_OBSERVATION_AGE):
                    s.fail("Selected target missing for 2 seconds")
                    return 0, None
                if s.hold_since is not None and now-s.hold_since >= HOLD_LIMIT:
                    s.pause("Tracking/video recovery paused | same ID retained; F resumes")
                    return 0, None
                if now-s.ui_at > 0.4:
                    s.hold("User interface delayed", now)
                    return 0, None
                if s.mode == "RECOVERING":
                    expired = s.soft_since is None or now-s.soft_since >= TARGET_GRACE_SECONDS
                    if expired:
                        s.hold("Target recovery expired", now)
                        return 0, None
                    if (o and o.good and o.target_id == s.selected and o.epoch == s.epoch and
                            now-o.captured <= MAX_OBSERVATION_AGE and o.boot == t.boot and
                            s.soft_frames >= SOFT_RECOVERY_FRAMES):
                        s.soft_since = None
                        s.soft_frames = 0
                        s.state("ARMED","Same target recovered; motion retained")
                    else:
                        previous = self.last_motion_observation
                        if (previous is None or previous.boot != t.boot or previous.epoch != s.epoch or
                                previous.target_id != s.selected or now-previous.captured > MAX_OBSERVATION_AGE):
                            s.hold("No fresh authorized observation for slowdown", now)
                            return 0, None
                        return 8, previous
                if o and (o.epoch != s.epoch or o.target_id != s.selected):
                    s.fail("Target selection changed unexpectedly")
                    return 0, None
                if (not o or not o.good or o.offset is None or
                        now-o.captured > MAX_OBSERVATION_AGE):
                    s.hold(o.reason if o and not o.good else "Frame delayed", now)
                    return 0, None
                if o.boot != t.boot:
                    s.fail("ESP32 session changed")
                    return 0, None
                if s.mode == "HOLD":
                    if (s.recovery_frames < RECOVERY_FRAMES or
                            now-s.recovery_started < RECOVERY_SPAN):
                        return 0, None
                    # Wait for confirmation that STOP reached the controller.
                    if t.mode != "DISARMED" or t.reason != "REMOTE_STOP":
                        return 0, None
                    s.hold_since = None
                    s.state("ARMED", "Following; video recovered")
                if o.frame_id != self.last_sent_frame:
                    return 2, o
                return None, None  # A stale frame must never keep movement alive.
            return (1 if mode == "PAUSED" else 0), None

    def run(self):
        log_file = None
        writer = None
        try:
            print("SC6 STABILITY-1: STOP-before-reset and steering diagnostics enabled.", flush=True)
            if self.log_path:
                self.log_path.parent.mkdir(parents=True, exist_ok=True)
                log_file = self.log_path.open("w", newline="", encoding="utf-8")
                writer = csv.writer(log_file)
                writer.writerow(["host_seconds", *Telemetry.__dataclass_fields__,
                                 "host_mode", "host_reason", "selected_id", "observation_frame",
                                 "observation_age_ms", "observation_good", "steering_offset",
                                 "capture_age_ms", "last_tx_command", "last_tx_sequence", "last_tx_age_ms",
                                 "target_confidence", "visible_ids", "target_recovery_ms"])
                print(f"Debug CSV: {self.log_path}", flush=True)
            while not self.shared.quit.is_set():
                now = time.monotonic()
                if now-self.last_hello >= 1.0:
                    self.sock.sendto(f"HELLO {self.session}\n".encode(), (self.host, PORT))
                    self.last_hello = now
                try:
                    data, remote = self.sock.recvfrom(1024)
                except socket.timeout:
                    data = None
                if data and remote == (self.host, PORT):
                    try:
                        t = decode_telemetry(data)
                    except (ValueError, UnicodeError):
                        t = None
                        if data.startswith(b"SC5 ") and not self.mismatch_warned:
                            self.mismatch_warned = True
                            print("Firmware mismatch: old SC5 detected. Upload the included SC6 sketch and both headers.", flush=True)
                    if t and t.session == self.session:
                        with self.shared.lock:
                            if self.seen_boot is not None and t.boot != self.seen_boot:
                                self.shared.fail("ESP32 rebooted")
                            self.seen_boot = t.boot
                            self.shared.telemetry = t
                            if t.mode == "FAULT" and not self.shared.reset_pending:
                                self.shared.fail("ESP32: " + t.reason)
                            if (self.shared.reset_pending and self.reset_sent and
                                self.reset_epoch == self.shared.epoch and
                                t.ack >= self.reset_sent and t.mode != "FAULT" and
                                t.reason == "RESET"):
                                self.shared.reset_pending = False
                                self.shared.reason = "Reset complete; select target"
                        if writer:
                            with self.shared.lock:
                                host_state = (self.shared.mode, self.shared.reason)
                            writer.writerow([time.time(), *t.__dict__.values(), *host_state,
                                             *self.debug_values(time.monotonic())])
                            log_file.flush()
                now = time.monotonic()
                command, observation = self.decision(now)
                if command is not None and (command == 2 or now-self.last_idle >= (0.04 if command == 8 else 0.08)):
                    self.send(command, now, observation)
                    self.last_idle = now
                    if command == 2 and observation: self.last_sent_frame = observation.frame_id
                    if command == 7:
                        if self.reset_epoch != self.shared.epoch:
                            self.reset_sent = self.sequence
                            self.reset_epoch = self.shared.epoch
                self.print_diagnostics(now)
        except OSError as error:
            self.shared.fail("Network: " + str(error))
        finally:
            for _ in range(3):
                try: self.send(0, time.monotonic())
                except OSError: pass
            self.sock.close()
            if log_file: log_file.close()

    def close(self):
        self.shared.quit.set()
        self.join(timeout=1.0)
