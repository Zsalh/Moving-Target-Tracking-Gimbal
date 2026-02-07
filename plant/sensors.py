"""Exogenous draws are indexed by sample, including during dropouts and FOV exits."""
import math
import cv2
import numpy as np

cv2.setNumThreads(1)


def imu_noise(cfg, n, rng):
    c = cfg['imu']
    density = np.repeat([math.radians(c['gyro_deg_s_sqrt_hz']), c['accel_g_sqrt_hz']], 3)
    bias = np.repeat([math.radians(c['bias_deg_s']), c['bias_g']], 3)
    walk = np.repeat([math.radians(c['walk_deg_s_sqrt_s']), c['walk_g_sqrt_s']], 3)
    noise = rng.normal(size=(n, 6)) * density * math.sqrt(500)
    noise += rng.normal(size=6) * bias
    noise += rng.normal(size=noise.shape).cumsum(axis=0) * walk * math.sqrt(.001)
    return noise


class Camera:
    def __init__(self, cfg, n, rng):
        c = cfg['camera']
        self.w, self.h = c['width'], c['height']
        self.f = self.w / (2 * math.tan(math.radians(c['hfov_deg']/2)))
        self.cx, self.cy = (self.w-1)/2, (self.h-1)/2
        self.period, self.delay = c['period_ms'], c['delay_ms']
        self.radius = c['radius_px']
        self.blur = .5*c['exposure_ms']/self.period
        frames = n//self.period+1
        self.drops = rng.random(frames) < c['drop']
        self.jitter = rng.normal(size=(frames, 2))*c['jitter_px']
        # A fixed dark-pattern noise field plus independent centroid jitter.
        self.dark = np.clip(rng.normal(18, 5, (self.h, self.w)), 0, 255).astype('uint8')
        self.prev = None

    def project(self, ray):
        x, y, z = ray
        if x <= 0:
            return None
        u, v = self.cx+self.f*y/x, self.cy+self.f*z/x
        if 0 <= u < self.w and 0 <= v < self.h:
            return u, v

    def render(self, uv, i):
        image = self.dark.copy()
        if uv is not None:
            x, y = uv
            a, b = self.prev or uv
            dx, dy = (x-a)*self.blur, (y-b)*self.blur
            x += self.jitter[i, 0]
            y += self.jitter[i, 1]
            # Short line spread approximates a symmetric exposure around the timestamp.
            def end(sign):
                return round(16*(x+sign*dx)), round(16*(y+sign*dy))
            cv2.line(image, end(-1), end(1), 238, 2*self.radius, cv2.LINE_AA, 4)
        self.prev = uv
        return image

    def detect(self, image):
        mask = cv2.threshold(image, 100, 255, cv2.THRESH_TOZERO)[1]
        m = cv2.moments(mask)
        if m['m00'] > 2500:
            return ((m['m10']/m['m00']-self.cx)/self.f,
                    (m['m01']/m['m00']-self.cy)/self.f)
