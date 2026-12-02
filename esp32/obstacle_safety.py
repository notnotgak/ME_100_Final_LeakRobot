"""DCLAR robot-side RCWL-1601 watchdog and bounded detour prototype.

Use on an ESP32-S3 with 4-pin TRIG/ECHO RCWL-1601, powered from 3V.
This is a scheduled ultrasonic measurement, NOT an electrical proximity IRQ.
The front sonar cannot guarantee side/rear clearance, or exact path rejoining.

Public API: ObstacleController(context_globals).service(radio), .blocked(),
.handle_command(radio, peer, text), .set_peer(peer), .motion_guard().
Water IRQ always takes priority. All motor control stays outside IRQ context.
"""
from machine import Pin, time_pulse_us
from time import sleep_us, ticks_ms, ticks_diff

# Verify these against your actual TFT Feather pinout and motor map.
TRIG_GPIO = 17   # A1 on the ESP32-S3 TFT Feather
ECHO_GPIO = 18   # A0 on the ESP32-S3 TFT Feather

SAMPLE_MS = 65             # Adafruit recommends >= 50 ms measurement cycle
ECHO_TIMEOUT_US = 25000    # ~4.3 m, bounded to avoid freezing main loop
STOP_CM = 30               # Tune for actual stopping distance + robot length
CLEAR_CM = 43              # Hysteresis; resume only with clear readings
CLEAR_SAMPLES = 3
FAULT_SAMPLES = 2
STALE_MS = 300
ALERT_REPEAT_MS = 1200

# Autonomous detouring is a lab demonstration; keep disabled in rack aisles.
AUTO_BYPASS_ENABLED = False
AUTO_REJOIN_UNVERIFIED = False  # If False, requires explicit visual confirmation
BYPASS_SIDE = -1           # -1 = left (negative pivot); +1 = right
OFFSET_CM = 18             # Side-step size (must exceed object+robot footprint)
PASS_CM = 30               # How far to move parallel to original track
MIN_REMAINING_CM = 42      # Reject detour if remaining forward path too short
BYPASS_DUTY_FRACTION = 1.0  # Same as measured path calibration duty; test at low speed
MAX_DETOURS_PER_SEGMENT = 1


class RCWL1601:
    def __init__(self, trig=TRIG_GPIO, echo=ECHO_GPIO):
        self.trig = Pin(trig, Pin.OUT, value=0)
        self.echo = Pin(echo, Pin.IN)
        self.last_ms = None

    def read_cm(self):
        self.trig.off()
        sleep_us(2)
        self.trig.on()
        sleep_us(10)
        self.trig.off()
        try:
            pulse = time_pulse_us(self.echo, 1, ECHO_TIMEOUT_US)
        except OSError:
            return None
        if pulse <= 0:
            return None
        # 343m/s -> 0.0343 cm/us; divide by 2 for outbound/return.
        distance = pulse * 0.01715
        return distance if 2.0 <= distance <= 435.0 else None


class ObstacleController:
    CLEAR = 'CLEAR'
    BLOCKED = 'BLOCKED'
    DETOUR = 'DETOUR'
    VERIFY = 'VERIFY'
    LOCKED = 'LOCKED'

    def __init__(self, context, sonar=None):
        self.c = context
        self.sonar = sonar or RCWL1601()
        self.mode = self.BLOCKED      # Fail closed until first clear valid sample.
        self.distance_cm = None
        self.last_good_ms = None
        self.last_sample_ms = None
        self.bad_reads = 0
        self.clear_reads = 0
        self.event_id = None
        self.sequence = 0
        self.peer = None
        self.last_tx_ms = None
        self.reason = 'STARTUP'
        self.blocked_since = ticks_ms()
        self.stage_index = -1
        self.stage_started = None
        self.stage_ms = 0
        self.stages = ()
        self.detour_count = 0
        self.detour_key = None
        self.pass_ms = 0
        self.pending_result = None

    def set_peer(self, peer):
        if self.peer is None:
            self.peer = peer

    def water_blocked(self):
        w = self.c.get('water')
        return w is not None and w.blocked()

    def blocked(self):
        return (self.mode != self.CLEAR or self.distance_cm is None
                or self.distance_cm < STOP_CM or self.last_good_ms is None
                or ticks_diff(ticks_ms(), self.last_good_ms) > STALE_MS)

    def _motors_off(self):
        self.c['stop_motors']()

    def _transmit(self, radio, message):
        if self.peer is None:
            return
        try:
            self.c['send_reply'](radio, self.peer, message)
        except Exception as error:
            print('OBSTACLE_TX_ERROR', error)

    def _tag(self):
        self.sequence += 1
        self.event_id = 'O%06X%04X' % (ticks_ms() & 0xFFFFFF, self.sequence & 0xFFFF)
        self.last_tx_ms = None

    def _pause_job(self):
        job = self.c.get('active_path_job')
        if job is not None and not job.get('paused'):
            if 'step_started_ms' in job:
                elapsed = max(0, ticks_diff(ticks_ms(), job['step_started_ms']))
                job['remaining_ms'] = max(0, job['step_duration_ms'] - elapsed)
            else:
                job['remaining_ms'] = job['steps'][job['step_index']][0]
            job['paused'] = True
        if self.c.get('active_motor_test') is not None:
            self.c['active_motor_test'] = None
            self.c['robot_pose_valid'] = False

    def _stop_event(self, cause):
        self._motors_off()
        self._pause_job()
        self.mode = self.BLOCKED
        self.blocked_since = ticks_ms()
        self.clear_reads = 0
        self.reason = cause
        self._tag()
        print('OBSTACLE_STOP', self.event_id, cause, self.distance_cm)

    def _notify(self, radio):
        if self.event_id is None:
            return
        now = ticks_ms()
        if self.mode == self.BLOCKED and (self.last_tx_ms is None or ticks_diff(now, self.last_tx_ms) >= ALERT_REPEAT_MS):
            job = self.c.get('active_path_job')
            mission = self.c.get('active_tile_mission')
            mid = mission['mission_id'] if mission else 'NONE'
            seq = job['segment']['sequence'] if job else -1
            dist = ('%.1f' % self.distance_cm) if self.distance_cm is not None else 'INVALID'
            self._transmit(radio, 'OBSTACLE_STOP|%s|%s|%d|%s|%s' %
                           (self.event_id, mid, seq, dist, self.reason))
            self.last_tx_ms = now
        if self.pending_result is not None:
            self._transmit(radio, self.pending_result)
            self.pending_result = None

    def _lock(self, reason):
        if self.event_id is None:
            self._tag()
        self._motors_off()
        self.mode = self.LOCKED
        self.reason = reason
        self.c['robot_pose_valid'] = False
        self.c['active_path_job'] = None
        self.c['active_tile_mission'] = None
        self.c['active_motor_test'] = None
        self._transmit(self._radio, 'OBSTACLE_ABORT|%s|%s' % (self.event_id or 'NONE', reason))

    def _resume(self, radio, label='CLEAR'):
        self.mode = self.CLEAR
        self.reason = label
        if self.event_id is not None:
            self._transmit(radio, 'OBSTACLE_RESUMED|%s|%s' % (self.event_id, label))
        job = self.c.get('active_path_job')
        if job is not None and job.get('paused') and not self.water_blocked():
            job['paused'] = False
            self.c['start_path_step'](job)

    def _calibrated_times(self):
        job = self.c.get('active_path_job')
        if job is None or job.get('step_index') is None:
            return None
        step = job['steps'][job['step_index']]
        speed = self.c.get('DRIVE_SPEED_MM_S')
        turn_rate = self.c.get('TURN_RATE_DEG_S')
        remaining = job.get('remaining_ms', 0)
        if not (step[1] == 1 and step[2] == 1 and speed and turn_rate):
            return None
        if remaining * speed / 10000.0 < MIN_REMAINING_CM:
            return None
        pivot_ms = int(90 * 1000 / turn_rate)
        side_ms = int(OFFSET_CM * 10 * 1000 / speed)
        pass_ms = int(PASS_CM * 10 * 1000 / speed)
        if pass_ms + 150 >= remaining or max(pivot_ms, side_ms, pass_ms) > 8000:
            return None
        if (self.detour_key == job.get('key') and self.detour_count >= MAX_DETOURS_PER_SEGMENT):
            return None
        return pivot_ms, side_ms, pass_ms

    def _begin_detour(self):
        times = self._calibrated_times()
        if times is None:
            return False
        pivot_ms, side_ms, pass_ms = times
        s = BYPASS_SIDE
        # (duration ms, left direction, right direction, requires forward clearance)
        self.stages = (
            (pivot_ms, s, -s, False),
            (side_ms, 1, 1, True),
            (pivot_ms, -s, s, False),
            (pass_ms, 1, 1, True),
            (pivot_ms, -s, s, False),
            (side_ms, 1, 1, True),
            (pivot_ms, s, -s, False),
        )
        self.mode = self.DETOUR
        self.pass_ms = pass_ms
        self.stage_index = -1
        self.detour_key = self.c['active_path_job']['key']
        self.detour_count += 1
        self._transmit(self._radio, 'OBSTACLE_BYPASS|%s|START' % self.event_id)
        self._advance_stage()
        return True

    def _advance_stage(self):
        self._motors_off()
        self.stage_index += 1
        if self.stage_index >= len(self.stages):
            self._motors_off()
            job = self.c.get('active_path_job')
            if job is None:
                self._lock('LOST_PATH_JOB')
                return
            job['remaining_ms'] = max(0, job['remaining_ms'] - self.pass_ms)
            # Open-loop returns approximately to the old lane; verification needed.
            if AUTO_REJOIN_UNVERIFIED:
                self._resume(self._radio, 'OPEN_LOOP_BYPASS_UNVERIFIED')
            else:
                self.mode = self.VERIFY
                self._transmit(self._radio, 'OBSTACLE_VERIFY|%s|INSPECT_ALIGNMENT' % self.event_id)
            return
        duration, left, right, forward = self.stages[self.stage_index]
        if forward and (self.distance_cm is None or self.distance_cm < CLEAR_CM):
            self._lock('BYPASS_FORWARD_NOT_CLEAR')
            return
        if self.water_blocked():
            self._lock('WATER_DURING_BYPASS')
            return
        duty = min(int(self.c['PATH_DUTY_U16'] * BYPASS_DUTY_FRACTION),
                   self.c['motor_driver'].MAX_DUTY_U16)
        self.c['motor_driver'].set_motors(duty, left, duty, right)
        self.stage_started = ticks_ms()
        self.stage_ms = duration

    def handle_command(self, radio, peer, text):
        if not text.startswith('OBSTACLE_'):
            return False
        if self.peer is not None and peer != self.peer:
            return True
        fields = text.split('|')
        if fields[0] == 'OBSTACLE_QUERY':
            self._transmit(radio, 'OBSTACLE_STATUS|%s|%s|%s' % (
                self.event_id or 'NONE', self.mode,
                'INVALID' if self.distance_cm is None else ('%.1f' % self.distance_cm)))
            return True
        if len(fields) != 2 or fields[1] != self.event_id:
            self._transmit(radio, 'OBSTACLE_ERROR|%s|STALE_ID' % (fields[1] if len(fields)>1 else 'NONE'))
            return True
        if fields[0] == 'OBSTACLE_CONFIRM' and self.mode == self.VERIFY:
            if (self.distance_cm is not None and self.distance_cm >= CLEAR_CM
                    and self.bad_reads == 0 and self.last_good_ms is not None
                    and ticks_diff(ticks_ms(), self.last_good_ms) <= STALE_MS
                    and not self.water_blocked()):
                self._resume(radio, 'OPERATOR_CONFIRMED')
            else:
                self._transmit(radio, 'OBSTACLE_ERROR|%s|PATH_NOT_CLEAR' % self.event_id)
            return True
        if fields[0] == 'OBSTACLE_RESET' and self.mode == self.LOCKED:
            # Reset never resumes an abandoned segment. Fresh pose calibration is required.
            if (self.distance_cm is not None and self.distance_cm >= CLEAR_CM
                    and self.bad_reads == 0 and self.last_good_ms is not None
                    and ticks_diff(ticks_ms(), self.last_good_ms) <= STALE_MS
                    and not self.water_blocked()):
                self.mode = self.CLEAR
                self._transmit(radio, 'OBSTACLE_RESET_ACK|%s|RECALIBRATE' % self.event_id)
            else:
                self._transmit(radio, 'OBSTACLE_ERROR|%s|STILL_BLOCKED' % self.event_id)
            return True
        self._transmit(radio, 'OBSTACLE_ERROR|%s|BAD_STATE' % self.event_id)
        return True

    def service(self, radio):
        self._radio = radio
        now = ticks_ms()
        if self.last_sample_ms is None or ticks_diff(now, self.last_sample_ms) >= SAMPLE_MS:
            self.last_sample_ms = now
            d = self.sonar.read_cm()
            if d is None:
                self.bad_reads += 1
                if self.bad_reads >= FAULT_SAMPLES and self.mode not in (self.LOCKED,):
                    if self.event_id is None:
                        self._stop_event('ECHO_TIMEOUT')
                    self._lock('ECHO_TIMEOUT')
            else:
                self.bad_reads = 0
                self.last_good_ms = now
                self.distance_cm = d
                if self.mode == self.CLEAR and d < STOP_CM:
                    self._stop_event('TOO_CLOSE')
                elif self.mode == self.BLOCKED:
                    self.clear_reads = self.clear_reads + 1 if d >= CLEAR_CM else 0
                    if self.clear_reads >= CLEAR_SAMPLES and not self.water_blocked():
                        self._resume(radio, 'OBSTACLE_REMOVED')
                elif self.mode == self.DETOUR:
                    if (self.stages and self.stage_index >= 0 and
                            self.stages[self.stage_index][3] and d < STOP_CM):
                        self._lock('DETOUR_BLOCKED')
        if self.mode == self.DETOUR:
            if self.water_blocked():
                self._lock('WATER_DURING_BYPASS')
            elif ticks_diff(now, self.stage_started) >= self.stage_ms:
                self._advance_stage()
        # Only request bypass when an obstacle persists AND a safe test lane is provided.
        if (AUTO_BYPASS_ENABLED and self.mode == self.BLOCKED
                and self.reason == 'TOO_CLOSE'
                and ticks_diff(now, self.blocked_since) >= 900
                and not self.water_blocked()):
            self._begin_detour()
        self._notify(radio)
