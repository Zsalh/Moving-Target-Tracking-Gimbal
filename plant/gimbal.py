"""Two-axis gimbal dynamics: pan and tilt motors turning the camera on a moving base.

Each axis keeps two numbers:
  q  joint angle: how far the motor has turned relative to whatever it is mounted on
  w  inertial rate about the motor's axis: how fast the part it carries is really turning in space

The motor pushes on w:  J dw/dt = torque - viscous * dq/dt - dry friction - cogging.
Friction and cogging depend on the joint (motor shaft) motion, not on the motion in space.
The joint rate is what is left of w after taking off the base's own rate about the same axis:
  pan:  dq/dt = w - r                                      (r: base yaw rate in base axes)
  tilt: dq/dt = w - (-sin(pan) p + cos(pan) q_rate)       (base rate about the tilted y axis)
So if the motor gives no torque and friction is strong enough, the joint does not slip and
the camera turns with the base. That is the first open-loop check.

Assumption: each moving part is balanced and symmetric about its own motor axis, so torques
from one axis leaking into the other (gyroscopic coupling) are left out.
"""

from math import atan2, cos, hypot, sin, tanh

from .rotations import apply, mul, ry, rz, transpose


class AxisParams:
    def __init__(self, d):
        self.inertia = d["inertia"]
        self.viscous = d["viscous"]
        self.coulomb = d["coulomb"]
        self.smoothing = d["coulomb_smoothing"]
        self.cog_amp = d["cogging_amp"]
        self.cog_cycles = d["cogging_cycles"]
        self.max_torque = d["max_torque"]

    def accel(self, torque, q, dq):
        """Angular acceleration of the axis in space, from the motor torque and the joint motion."""
        torque = max(-self.max_torque, min(self.max_torque, torque))
        friction = self.viscous * dq + self.coulomb * tanh(dq / self.smoothing)
        cogging = self.cog_amp * sin(self.cog_cycles * q)
        return (torque - friction - cogging) / self.inertia


class Gimbal:
    def __init__(self, cfg, base, pan=0.0, tilt=0.0):
        """cfg: the gimbal section of config.yaml. base: a BaseMotion. The camera starts at rest
        relative to the base."""
        self.pan_p = AxisParams(cfg["pan"])
        self.tilt_p = AxisParams(cfg["tilt"])
        self.base = base
        p, q, r = base.body_rates(0.0)
        # state: [pan angle, pan inertial rate, tilt angle, tilt inertial rate]
        self.x = [pan, r, tilt, -sin(pan) * p + cos(pan) * q]
        self.t = 0.0

    def _base_about_axes(self, t, pan):
        """Base rate about the pan axis and about the (panned) tilt axis."""
        p, q, r = self.base.body_rates(t)
        return r, -sin(pan) * p + cos(pan) * q

    def joint_rates(self, t=None, x=None):
        t = self.t if t is None else t
        pan, w_pan, tilt, w_tilt = self.x if x is None else x
        b_pan, b_tilt = self._base_about_axes(t, pan)
        return w_pan - b_pan, w_tilt - b_tilt

    def _deriv(self, t, x, tau_pan, tau_tilt):
        dpan, dtilt = self.joint_rates(t, x)
        return (dpan, self.pan_p.accel(tau_pan, x[0], dpan),
                dtilt, self.tilt_p.accel(tau_tilt, x[2], dtilt))

    def step(self, dt, tau_pan=0.0, tau_tilt=0.0):
        """One RK4 step with the motor torques held fixed over the step (as a real driver does)."""
        t, x = self.t, self.x
        k1 = self._deriv(t, x, tau_pan, tau_tilt)
        k2 = self._deriv(t + dt / 2, [a + dt / 2 * k for a, k in zip(x, k1)], tau_pan, tau_tilt)
        k3 = self._deriv(t + dt / 2, [a + dt / 2 * k for a, k in zip(x, k2)], tau_pan, tau_tilt)
        k4 = self._deriv(t + dt, [a + dt * k for a, k in zip(x, k3)], tau_pan, tau_tilt)
        self.x = [a + dt / 6 * (b + 2 * c + 2 * d + e) for a, b, c, d, e in zip(x, k1, k2, k3, k4)]
        self.t = t + dt

    @property
    def pan(self):
        return self.x[0]

    @property
    def tilt(self):
        return self.x[2]

    def camera_attitude(self):
        """Camera-to-world rotation: base attitude, then pan about z, then tilt about y.
        With z down, a positive turn about y lifts the boresight, so positive tilt looks up."""
        return mul(self.base.attitude(self.t), mul(rz(self.pan), ry(self.tilt)))

    def camera_rates(self):
        """Angular rate of the camera in its own axes: what a gyro on the camera would sense."""
        p, q, r = self.base.body_rates(self.t)
        dpan, dtilt = self.joint_rates()
        w_pan_frame = apply(transpose(rz(self.pan)), (p, q, r + dpan))
        wx, wy, wz = apply(transpose(ry(self.tilt)), w_pan_frame)
        return wx, wy + dtilt, wz


def pointing_error(cam_to_world, target_ned):
    """Where the target sits relative to the boresight, as seen by the camera (rad).
    Returns (total angle off the boresight, pan error, tilt error). Positive pan error means the
    target is to the right; positive tilt error means it is above."""
    c = apply(transpose(cam_to_world), target_ned)
    total = atan2(hypot(c[1], c[2]), c[0])
    return total, atan2(c[1], c[0]), atan2(-c[2], c[0])
