"""RCWL-1601 stop-only safety for DCLAR's existing ObstacleController API.

No detours. The main robot loop polls the sensor every 65 ms.
"""
from machine import Pin, time_pulse_us
from time import sleep_us, ticks_ms, ticks_diff

TRIG_GPIO = 17
ECHO_GPIO = 18
STOP_CM = 30
CLEAR_CM = 43
CLEAR_SAMPLES = 3
SAMPLE_MS = 65
ECHO_TIMEOUT_US = 25000
STALE_MS = 250
ALERT_REPEAT_MS = 1200


class RCWL1601:
    def __init__(self):
        self.trig = Pin(TRIG_GPIO, Pin.OUT, value=0)
        self.echo = Pin(ECHO_GPIO, Pin.IN)

    def read_cm(self):
        self.trig.off()
        sleep_us(2)
        self.trig.on()
        sleep_us(10)
        self.trig.off()
        try:
            duration = time_pulse_us(self.echo, 1, ECHO_TIMEOUT_US)
        except OSError:
            return None
        cm = duration * 0.01715
        return cm if duration > 0 and 2 <= cm <= 435 else None


class ObstacleController:
    CLEAR = 'CLEAR'
    BLOCKED = 'BLOCKED'
    LOCKED = 'LOCKED'  # Compatible with existing robot fatal-error guard.

    def __init__(self, context, sonar=None):
        self.c = context
        self.sonar = sonar or RCWL1601()
        self.mode = self.BLOCKED  # Fail closed until three safe measurements.
        self.distance_cm = None
        self.reason = 'STARTUP'
        self.last_sample_ms = None
        self.last_good_ms = None
        self.clear_reads = 0
        self.event_id = None
        self.sequence = 0
        self.last_tx_ms = None
        self.peer = None

    def set_peer(self, peer):
        if self.peer is None:
            self.peer = peer

    def water_blocked(self):
        water = self.c.get('water')
        return water is not None and water.blocked()

    def blocked(self):
        return (self.mode != self.CLEAR or self.distance_cm is None or
                self.distance_cm < STOP_CM or self.last_good_ms is None or
                ticks_diff(ticks_ms(), self.last_good_ms) > STALE_MS)

    def _send(self, radio, text):
        if self.peer is not None:
            try:
                self.c['send_reply'](radio, self.peer, text)
            except Exception as error:
                print('OBSTACLE_TX_ERROR', error)

    def _stop(self, cause):
        self.c['stop_motors']()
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
        self.mode = self.BLOCKED
        self.clear_reads = 0
        self.reason = cause
        self.sequence += 1
        self.event_id = 'O%06X%04X' % (ticks_ms() & 0xFFFFFF,
                                        self.sequence & 0xFFFF)
        self.last_tx_ms = None
        print('OBSTACLE_STOP', cause, self.distance_cm)

    def _resume(self, radio):
        if self.water_blocked():
            return
        self.mode = self.CLEAR
        if self.event_id is not None:
            self._send(radio, 'OBSTACLE_RESUMED|%s|OBSTACLE_REMOVED' % self.event_id)
        self.event_id = None
        job = self.c.get('active_path_job')
        if job is not None and job.get('paused'):
            job['paused'] = False
            if job.get('remaining_ms', 0) > 0:
                self.c['start_path_step'](job)
            else:
                job['step_started_ms'] = ticks_ms()
                job['step_duration_ms'] = 0

    def handle_command(self, radio, peer, text):
        if not text.startswith('OBSTACLE_'):
            return False
        if self.peer is not None and peer != self.peer:
            return True
        if text == 'OBSTACLE_QUERY':
            cm = 'INVALID' if self.distance_cm is None else '%.1f' % self.distance_cm
            self._send(radio, 'OBSTACLE_STATUS|%s|%s|%s' % (
                self.event_id or 'NONE', self.mode, cm))
        else:
            self._send(radio, 'OBSTACLE_ERROR|%s|UNSUPPORTED_COMMAND' % (
                self.event_id or 'NONE'))
        return True

    def service(self, radio):
        if self.mode == self.LOCKED:
            self.c['stop_motors']()
            return
        now = ticks_ms()
        if self.last_sample_ms is None or ticks_diff(now, self.last_sample_ms) >= SAMPLE_MS:
            self.last_sample_ms = now
            self.distance_cm = self.sonar.read_cm()
            d = self.distance_cm
            if d is None or d < STOP_CM:
                if self.mode != self.BLOCKED or self.event_id is None:
                    self._stop('NO_ECHO' if d is None else 'TOO_CLOSE')
                else:
                    self.c['stop_motors']()
                    self.clear_reads = 0
            else:
                self.last_good_ms = now
                if self.mode == self.BLOCKED:
                    self.clear_reads = self.clear_reads + 1 if d >= CLEAR_CM else 0
                    if self.clear_reads >= CLEAR_SAMPLES:
                        self._resume(radio)
        if self.mode == self.BLOCKED and self.event_id is not None:
            if self.last_tx_ms is None or ticks_diff(now, self.last_tx_ms) >= ALERT_REPEAT_MS:
                mission = self.c.get('active_tile_mission')
                job = self.c.get('active_path_job')
                mid = mission['mission_id'] if mission else 'NONE'
                seq = job['segment']['sequence'] if job else -1
                cm = 'INVALID' if self.distance_cm is None else '%.1f' % self.distance_cm
                self._send(radio, 'OBSTACLE_STOP|%s|%s|%d|%s|%s' % (
                    self.event_id, mid, seq, cm, self.reason))
                self.last_tx_ms = now
