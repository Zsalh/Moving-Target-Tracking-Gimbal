"""Open-loop runs of the plant (fixed motor torques, no controller) for the Step 1 checks."""

from math import degrees

import numpy as np

from .gimbal import Gimbal, pointing_error
from .motion import BaseMotion, TargetMotion


def run(cfg, base_name, duration, tau_pan=0.0, tau_tilt=0.0, target_name="still", gimbal_cfg=None,
        log_every=10):
    """Step the plant with constant torques. Returns a dict of NumPy arrays, logged every
    log_every plant steps. Angles in the log are degrees."""
    dt = cfg["sim"]["plant_dt"]
    base = BaseMotion(cfg["base"][base_name])
    target = TargetMotion(cfg["target"][target_name])
    g = Gimbal(gimbal_cfg or cfg["gimbal"], base)
    keys = ("t", "base_roll", "base_pitch", "base_yaw", "pan", "tilt", "pan_rate", "tilt_rate",
            "err", "err_pan", "err_tilt")
    log = {k: [] for k in keys}
    steps = int(round(duration / dt))
    for i in range(steps + 1):
        if i % log_every == 0:
            roll, pitch, yaw = base.angles(g.t)
            dpan, dtilt = g.joint_rates()
            err = pointing_error(g.camera_attitude(), target.position(g.t))
            row = (g.t, roll, pitch, yaw, g.pan, g.tilt, dpan, dtilt) + err
            for k, v in zip(keys, row):
                log[k].append(v if k == "t" or k.endswith("_rate") else degrees(v))
        if i < steps:
            g.step(dt, tau_pan, tau_tilt)
    return {k: np.array(v) for k, v in log.items()}


def step_response_by_hand(p, tau, t):
    """Joint rate and angle after a constant torque, base still, starting from rest.
    J dw/dt = tau - b w - Tc  gives  w = w_end (1 - exp(-t/T)),  w_end = (tau - Tc)/b,  T = J/b,
    and the angle is the integral of that. Cogging is left out; dry friction is taken at full
    size from the start (the joint is always turning forward)."""
    w_end = (tau - p["coulomb"]) / p["viscous"]
    T = p["inertia"] / p["viscous"]
    rate = w_end * (1.0 - np.exp(-t / T))
    angle = w_end * (t - T * (1.0 - np.exp(-t / T)))
    return rate, angle, w_end, T
