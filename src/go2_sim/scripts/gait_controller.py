#!/usr/bin/env python3
"""Trot gait + posture controller for Go2 in gz-sim.
Subscribes /model/go2/cmd_vel (Twist), /model/go2/posture (Double: body
height m; negative = lie down), /model/go2/imu (attitude feedback).
Publishes 12 joint position commands. Gains tunable via GO2_* env vars."""
import math, os, threading, time
from gz.transport13 import Node
from gz.msgs10.twist_pb2 import Twist
from gz.msgs10.double_pb2 import Double
from gz.msgs10.imu_pb2 import IMU

L1 = L2 = 0.213
LEGS = {'FL': (0.1934, 0.142), 'FR': (0.1934, -0.142),
        'RL': (-0.1934, 0.142), 'RR': (-0.1934, -0.142)}
PHASE = {'FL': 0.0, 'RR': 0.0, 'FR': 0.5, 'RL': 0.5}  # trot diagonal pairs
WALK_PHASE = {'FL': 0.0, 'RR': 0.25, 'FR': 0.5, 'RL': 0.75}  # one swing leg at a time
WALK_PHASES = [WALK_PHASE,
               {'FL': 0.0, 'FR': 0.25, 'RR': 0.5, 'RL': 0.75},   # rotary
               {'FL': 0.0, 'RL': 0.25, 'RR': 0.5, 'FR': 0.75}]   # left pair then right

def _env(name, default):
    return float(os.environ.get('GO2_' + name, default))

FREQ = _env('FREQ', 2.0)          # trot frequency Hz
STRIDE_K = _env('STRIDE_K', 0.14) # stride amplitude per m/s commanded
LIFT = _env('LIFT', 0.06)         # swing foot lift m
SPLAY = _env('SPLAY', 0.06)       # static hip abduction rad (wider stance)
ROLL_K = _env('ROLL_K', 0.10)     # leg length correction per rad roll
PITCH_K = _env('PITCH_K', 0.10)   # leg length correction per rad pitch
WALK_FREQ = _env('WALK_FREQ', 1.2)
WALK_LIFT = _env('WALK_LIFT', 0.13)      # clear 0.08 m riser
WALK_STRIDE_K = _env('WALK_STRIDE_K', 0.36)
WALK_ATT_K = _env('WALK_ATT_K', 0.25)    # stronger roll/pitch levelling on stairs
WALK_PHASE_ORDER = int(_env('WALK_PHASE_ORDER', 0)) % len(WALK_PHASES)
WALK_ATT_CLAMP = _env('WALK_ATT_CLAMP', 0.06)  # max leg-length levelling correction m
WALK_FX_BIAS = _env('WALK_FX_BIAS', -0.03)       # foot x offset m (<0 shifts COM forward)
YAW_DAMP = _env('YAW_DAMP', 0.0)               # yaw-rate damping gain (IMU gyro)
WALK_SPLAY = _env('WALK_SPLAY', 0.20)         # wider stance in walk mode
WALK_DUTY = _env('WALK_DUTY', 0.75)            # stance fraction in walk mode
YAW_HOLD = _env('YAW_HOLD', 0.0)               # heading-hold gain when yaw cmd is 0
ATT_RATE_K = _env('ATT_RATE_K', 0.0)           # roll/pitch rate damping in leg length
CMD_TIMEOUT = _env('CMD_TIMEOUT', 0.5)         # cmd_vel watchdog timeout s (<=0 disables)

def ik(x, z):
    """2-link IK in sagittal plane. x forward, z down positive from hip.
    Returns (thigh, calf) gz joint angles: axis +y, knee-back, calf<0."""
    d = min(math.hypot(x, z), L1 + L2 - 0.005)
    a = math.acos(max(-1, min(1, (L1*L1 + d*d - L2*L2) / (2*L1*d))))
    thigh = math.atan2(x, z) - a
    calf = -(math.pi - math.acos(max(-1, min(1, (L1*L1 + L2*L2 - d*d) / (2*L1*L2)))))
    return -thigh, calf

class Controller:
    def __init__(self):
        self.node = Node()
        self._lock = threading.Lock()
        self.vx = self.vy = self.yaw = 0.0
        self._cmd_dirty = False
        self._cmd_t = None
        self.height_target = 0.32
        self.height = 0.32
        self.roll = self.pitch = 0.0
        self.yaw_rate = 0.0
        self.roll_rate = self.pitch_rate = 0.0
        self.yaw_now = 0.0
        self.yaw_target = None
        self._last_t = None
        self.jump_t = None  # jump state machine start time
        self._jump_prev_height = 0.32
        self.gait = 0  # 0=trot, 1=walk (stairs)
        self.pubs = {f'{leg}_{j}': self.node.advertise(f'/model/go2/{leg}_{j}_cmd', Double)
                     for leg in LEGS for j in ('hip', 'thigh', 'calf')}
        self.node.subscribe(Twist, '/model/go2/cmd_vel', self._cmd)
        self.node.subscribe(Double, '/model/go2/posture', self._posture)
        self.node.subscribe(IMU, '/model/go2/imu', self._imu)
        self.node.subscribe(Double, '/model/go2/jump', self._jump)
        self.node.subscribe(Double, '/model/go2/gait', self._gait)

    def _cmd(self, m):
        vx, vy, yaw = m.linear.x, m.linear.y, m.angular.z
        if not (math.isfinite(vx) and math.isfinite(vy) and math.isfinite(yaw)):
            return
        with self._lock:
            self.vx, self.vy, self.yaw = vx, vy, yaw
            self._cmd_dirty = True

    def _posture(self, m):
        if not math.isfinite(m.data):
            return
        with self._lock:
            self.height_target = 0.09 if m.data < 0 else max(0.09, min(0.39, m.data))  # negative = lie

    def _jump(self, m):
        if not math.isfinite(m.data):
            return
        with self._lock:
            if self.jump_t is None and m.data > 0:
                self.jump_t = -1.0  # armed; step() stamps start time

    def _gait(self, m):
        if not math.isfinite(m.data):
            return
        self.gait = 1 if m.data >= 0.5 else 0

    def _imu(self, m):
        q = m.orientation
        self.roll = math.atan2(2*(q.w*q.x + q.y*q.z), 1 - 2*(q.x*q.x + q.y*q.y))
        self.pitch = math.asin(max(-1, min(1, 2*(q.w*q.y - q.z*q.x))))
        self.yaw_rate = m.angular_velocity.z
        self.roll_rate = m.angular_velocity.x
        self.pitch_rate = m.angular_velocity.y
        self.yaw_now = math.atan2(2*(q.w*q.z + q.x*q.y), 1 - 2*(q.y*q.y + q.z*q.z))

    def step(self, t):
        dt = 0.001 if self._last_t is None else max(0.0, min(0.05, t - self._last_t))
        self._last_t = t
        with self._lock:
            if self._cmd_dirty:
                self._cmd_t = t
                self._cmd_dirty = False
            if self._cmd_t is not None and CMD_TIMEOUT > 0 and (t - self._cmd_t) > CMD_TIMEOUT:
                self.vx = self.vy = self.yaw = 0.0
                self._cmd_t = None
            vx, vy, yaw = self.vx, self.vy, self.yaw
            # jump state machine: crouch -> explosive extend -> tuck -> recover
            if self.jump_t is not None:
                if self.jump_t < 0:
                    self.jump_t = t
                    self._jump_prev_height = self.height_target
                jt = t - self.jump_t
                if jt < 0.35:
                    self.height_target, rate = 0.17, 0.8
                elif jt < 0.55:
                    self.height_target, rate = 0.40, 1.6
                elif jt < 0.95:
                    self.height_target, rate = 0.24, 1.2
                elif jt < 1.6:
                    self.height_target, rate = self._jump_prev_height, 0.5
                else:
                    self.height_target = self._jump_prev_height
                    self.jump_t = None
                    rate = 0.12
            else:
                rate = 0.12
            height_target = self.height_target
        # smooth posture transitions (stand/crouch/lie)
        dh = height_target - self.height
        self.height += max(-rate*dt, min(rate*dt, dh))

        moving = math.hypot(vx, vy) > 0.03 or abs(yaw) > 0.03
        walk = self.gait == 1
        freq = (WALK_FREQ if walk else FREQ) if moving else 0.0
        duty = WALK_DUTY if walk else 0.5
        stride_k = WALK_STRIDE_K if walk else STRIDE_K
        lift_max = WALK_LIFT if walk else LIFT
        att_k = WALK_ATT_K if walk else None
        yaw_eff = yaw - YAW_DAMP * self.yaw_rate
        if YAW_HOLD and moving:
            if abs(yaw) > 0.03 or self.yaw_target is None:
                self.yaw_target = self.yaw_now
            err = (self.yaw_now - self.yaw_target + math.pi) % (2*math.pi) - math.pi
            yaw_eff -= YAW_HOLD * err
        elif not moving:
            self.yaw_target = None
        for leg, (hx, hy) in LEGS.items():
            if freq:
                ph = (t * freq + (WALK_PHASES[WALK_PHASE_ORDER] if walk else PHASE)[leg]) % 1.0
                if ph < duty:     # stance: linear backward sweep, grounded
                    sweep = 1 - 2*ph/duty
                    lift = 0.0
                else:             # swing: cycloid return, lifted
                    s = (ph - duty) / (1 - duty)
                    sweep = -1 + 2*(s - math.sin(2*math.pi*s)/(2*math.pi))
                    lift = lift_max * (1 - math.cos(2*math.pi*s)) / 2
            else:
                sweep, lift = 0.0, 0.0
            fx = (vx * stride_k - yaw_eff * hy * 0.15) * sweep
            if walk and moving:
                fx += WALK_FX_BIAS
            fy = (vy * stride_k * 0.9 + yaw_eff * hx * 0.15) * sweep
            cap = WALK_ATT_CLAMP if walk else 0.06
            clamp = lambda v: max(-cap, min(cap, v))  # cap: avoid rearing feedback
            leg_h = (self.height - lift
                     - clamp((att_k or ROLL_K) * self.roll + ATT_RATE_K * self.roll_rate) * (1 if hy > 0 else -1)
                     + clamp((att_k or PITCH_K) * self.pitch + ATT_RATE_K * self.pitch_rate) * (1 if hx > 0 else -1))
            hip = math.atan2(fy, max(self.height, 0.12)) + (WALK_SPLAY if walk else SPLAY) * (1 if hy > 0 else -1)
            thigh, calf = ik(fx, max(leg_h, 0.08))
            for j, val in (('hip', hip), ('thigh', thigh), ('calf', calf)):
                m = Double(); m.data = val
                self.pubs[f'{leg}_{j}'].publish(m)

    def run(self):
        t0 = time.time()
        while True:
            self.step(time.time() - t0)
            time.sleep(0.002)

if __name__ == '__main__':
    Controller().run()
