"""Base (platform) motion and target motion, both set by profiles in config.yaml."""

from math import cos, pi, radians, sin

from .rotations import euler321


class _Angle:
    """One Euler angle: offset + rate * t + a sum of sines. Gives the angle and its rate exactly."""

    def __init__(self, spec):
        self.offset = radians(spec.get("offset_deg", 0.0))
        self.rate = radians(spec.get("rate_deg_s", 0.0))
        self.sines = [(radians(a), 2.0 * pi * hz, radians(ph)) for a, hz, ph in spec.get("sines", [])]

    def value(self, t):
        return self.offset + self.rate * t + sum(a * sin(w * t + ph) for a, w, ph in self.sines)

    def rate_at(self, t):
        return self.rate + sum(a * w * cos(w * t + ph) for a, w, ph in self.sines)


class BaseMotion:
    """Attitude of the platform over time. Roll, pitch and yaw are known exactly at any t."""

    def __init__(self, profile):
        profile = profile or {}
        self.roll, self.pitch, self.yaw = (_Angle(profile.get(n, {})) for n in ("roll", "pitch", "yaw"))

    def angles(self, t):
        return self.roll.value(t), self.pitch.value(t), self.yaw.value(t)

    def attitude(self, t):
        """Base-to-world rotation."""
        return euler321(*self.angles(t))

    def body_rates(self, t):
        """Angular rate of the base in its own axes (p, q, r), from the Euler angle rates."""
        phi, theta, _ = self.angles(t)
        dphi, dtheta, dpsi = self.roll.rate_at(t), self.pitch.rate_at(t), self.yaw.rate_at(t)
        sphi, cphi = sin(phi), cos(phi)
        sth, cth = sin(theta), cos(theta)
        p = dphi - dpsi * sth
        q = dtheta * cphi + dpsi * cth * sphi
        r = -dtheta * sphi + dpsi * cth * cphi
        return p, q, r


class TargetMotion:
    """Where the target is (world NED, metres) at time t."""

    def __init__(self, profile):
        self.kind = profile["type"]
        self.p = profile

    def position(self, t):
        p = self.p
        if self.kind == "still":
            return tuple(p["pos"])
        if self.kind == "line":
            return tuple(s + v * t for s, v in zip(p["start"], p["vel"]))
        if self.kind == "circle":
            w = p["speed"] / p["radius"]
            c = p["center"]
            return (c[0] + p["radius"] * cos(w * t), c[1] + p["radius"] * sin(w * t), c[2])
        if self.kind == "weave":
            pos = [s + v * t for s, v in zip(p["start"], p["vel"])]
            for axis, amp, hz, ph in p["sines"]:
                pos[int(axis)] += amp * sin(2.0 * pi * hz * t + radians(ph))
            return tuple(pos)
        raise ValueError("unknown target type " + self.kind)
