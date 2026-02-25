"""Python plant, discrete sensor scheduling and host C++ interface."""
import ctypes as ct
import math
import subprocess
import sys
from copy import deepcopy
from pathlib import Path
from time import perf_counter_ns

import numpy as np
from . import config
from .gimbal import Gimbal, pointing_error
from .motion import BaseMotion, TargetMotion
from .rotations import apply, transpose, az_el, euler321
from .sensors import Camera, imu_noise

ROOT = Path(config.ROOT)
LIB = ROOT/'build'/('track.dll' if sys.platform == 'win32' else 'track.so')
MODES = ('camera', 'imu', 'late', 'aligned', 'search')
FIELDS = ('t roll pitch yaw pan tilt north east down los ex ey outside stale '
          'age_ms tau_pan tau_tilt demand_pan demand_tilt gx gy gz fx fy fz '
          'capture detected_x detected_y forward_x forward_y forward_z host_ns').split()


def settings():
    cfg = config.load()
    cfg.update(config.load(ROOT/'experiment.yaml'))
    return cfg


def build():
    LIB.parent.mkdir(exist_ok=True)
    subprocess.run(['g++', '-O2', '-std=c++17', '-Wall', '-Wextra', '-Werror',
                    '-ffp-contract=off', '-fno-math-errno', '-shared', '-fPIC',
                    str(ROOT/'firmware/host.cpp'), '-o', str(LIB)], check=True)


class Input(ct.Structure):
    _fields_ = [(k, ct.c_int) for k in ('tick', 'mode', 'capture')] + [
        (k, ct.c_float) for k in 'gx gy gz fx fy fz wp wt right down'.split()]


class Output(ct.Structure):
    _fields_ = [(k, ct.c_float) for k in 'pan tilt cp ct x y z'.split()] + [('last', ct.c_int)]


class Host:
    def __init__(self):
        self.fn = ct.CDLL(str(LIB)).advance
        self.fn.argtypes = [ct.POINTER(Input), ct.POINTER(Output)]
        self.fn.restype = None
        self.out = Output()

    def __call__(self, packet):
        self.fn(ct.byref(packet), ct.byref(self.out))
        return self.out


class SampledBase(BaseMotion):
    """Tabulate the analytic base rates on the RK4 half-step grid."""
    def __init__(self, profile, n, dt):
        super().__init__(profile)
        self.grid = dt/2
        t = np.arange(round(.001*n/self.grid)+3)*self.grid
        def sample(a):
            angle, rate = a.offset+a.rate*t, np.full_like(t, a.rate)
            for amp, w, ph in a.sines:
                angle += amp*np.sin(w*t+ph)
                rate += amp*w*np.cos(w*t+ph)
            return angle, rate
        r, dr = sample(self.roll)
        p, dp = sample(self.pitch)
        y, dy = sample(self.yaw)
        self.rates = np.stack((dr-dy*np.sin(p), dp*np.cos(r)+dy*np.cos(p)*np.sin(r),
                               -dp*np.sin(r)+dy*np.cos(p)*np.cos(r)), axis=1).tolist()

    def body_rates(self, t):
        return self.rates[round(t/self.grid)]


def scenario(cfg, case, seed):
    base = deepcopy(cfg['base']['still' if case=='step' else 'shake_turn'])
    target = deepcopy(cfg['target']['still' if case in ('step','hold') else 'weave'])
    if case=='trial':
        rng = np.random.default_rng([seed, 13])
        for angle in base.values():
            for sine in angle['sines']:
                sine[0] *= rng.uniform(.65, 1.5)
                sine[2] = rng.uniform(-180, 180)
        target['vel'][1] *= rng.uniform(.5, 1.7)
        for sine in target['sines']:
            sine[1] *= rng.uniform(.6, 1.5)
            sine[2] *= rng.uniform(.75, 1.4)
            sine[3] = rng.uniform(-180, 180)
    return base, TargetMotion(target)


def simulate(cfg, case='track', mode='aligned', seed=7, duration=None, driver=None):
    if case not in ('step','hold','track','outage','trial','exit'):
        raise ValueError(case)
    n = round((duration or cfg['sim']['duration'])*1000)
    dt = cfg['sim']['plant_dt']
    sub = round(.001/dt)
    if cfg['sim']['control_dt']!=.001 or abs(sub*dt-.001)>1e-12:
        raise ValueError('Requires 1 ms control with an integral number of RK4 steps')
    spec, target = scenario(cfg, case, seed)
    base = SampledBase(spec, n, dt)
    g = Gimbal(cfg['gimbal'], base)
    camera = Camera(cfg, n, np.random.default_rng([seed, 1]))
    noise = imu_noise(cfg, n, np.random.default_rng([seed, 2])).tolist()
    pending = {}
    run = driver or Host()
    log = np.empty((n, len(FIELDS)))
    kind = MODES.index(mode)
    for i in range(n):
        t = i*.001
        xyz = target.position(t)
        if case=='step':
            xyz = (50., 50.*math.tan(math.radians(5 if i>=1000 else 0)), 0.)
        if case=='exit' and 2000<=i<3000:
            xyz = (0., 60., 0.)
        R = g.camera_attitude()
        ray = apply(transpose(R), xyz)
        uv = camera.project(ray)
        if i%camera.period==0:
            k = i//camera.period
            obs = camera.detect(camera.render(uv, k))
            blank = case=='outage' and 2000<=i<2600
            if obs and not (camera.drops[k] or blank):
                pending[i+camera.delay] = (i, *obs)
        stamp, x, y = pending.pop(i, (-1, 0., 0.))
        # A co-located accelerometer measures -down in camera coordinates.
        inertial = (*g.camera_rates(), *(-a for a in R[2]))
        sensors = tuple(a+b for a,b in zip(inertial,noise[i]))
        packet = Input(i, kind, stamp, *sensors, *g.joint_rates(), x, y)
        before = perf_counter_ns()
        u = run(packet)
        elapsed = perf_counter_ns()-before
        age = i-u.last if u.last>=0 else -1
        stale = age<0 or age>150
        log[i] = (t, *base.angles(t), g.pan, g.tilt, *xyz,
                  *map(math.degrees, pointing_error(R, xyz)), uv is None, stale, age,
                  u.pan, u.tilt, u.cp, u.ct, *sensors, stamp, x, y, u.x, u.y, u.z, elapsed)
        for _ in range(sub):
            g.step(dt, u.pan, u.tilt)
    if not np.isfinite(log).all():
        raise ValueError('nonfinite trace')
    return dict(zip(FIELDS,log.T))


def metrics(cfg, log, start=0):
    sl = slice(round(start*1000), None)
    e = log['los'][sl]
    return dict(seconds=len(e)/1000, rms_deg=np.sqrt(np.mean(e**2)),
                p95_deg=np.percentile(e,95), peak_deg=e.max(),
                above_s=np.sum(e>cfg['study']['goal_deg'])/1000,
                outside_s=log['outside'][sl].sum()/1000,
                stale_s=log['stale'][sl].sum()/1000,
                saturated_s=np.sum(np.maximum(abs(log['tau_pan'][sl]),
                                              abs(log['tau_tilt'][sl]))>=.079999)/1000)

