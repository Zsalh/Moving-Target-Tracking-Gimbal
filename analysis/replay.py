"""Presentation geometry and sensor reconstruction, independent of the controller."""
import ctypes as ct
from functools import lru_cache
import math
import subprocess
import sys

import cv2
import numpy as np
from matplotlib import get_data_path
from PIL import ImageFont
from plant.closed import ROOT, settings
from plant.rotations import euler321, ry, rz
from plant.sensors import Camera

W, H = 1600, 900
BG = '#0c1118'
PANEL = '#111922'
LINE = '#2a3643'
TEXT = '#f0f4f8'
MUTED = '#9baec0'
GREEN = '#59dcc2'
AMBER = '#f2af64'
SKY = '#83b5ff'
MODES = {'aligned': ('Time-aligned', GREEN), 'camera': ('Camera only', SKY),
         'late': ('Uncompensated', AMBER), 'imu': ('Gyro hold', '#d1a0f6')}


@lru_cache(None)
def font(size, face):
    name = {'bold': 'DejaVuSans-Bold', 'mono': 'DejaVuSansMono', 'regular': 'DejaVuSans'}[face]
    return ImageFont.truetype(str(get_data_path()) + '/fonts/ttf/' + name + '.ttf', size)


def label(draw, xy, text, size=16, color=TEXT, face='regular', anchor='lm'):
    draw.text(xy, text, font=font(size, face), fill=color, anchor=anchor)


def rotations(log, i):
    base = np.array(euler321(*(log[k][i] for k in ('roll', 'pitch', 'yaw'))))
    pan = base @ rz(log['pan'][i])
    return base, pan, pan @ ry(log['tilt'][i])


@lru_cache(None)
def native():
    source = ROOT/'analysis/optics.cpp'
    lib = ROOT/'build'/('optics.dll' if sys.platform == 'win32' else 'optics.so')
    lib.parent.mkdir(exist_ok=True)
    if not lib.exists() or source.stat().st_mtime_ns > lib.stat().st_mtime_ns:
        subprocess.run(['g++', '-std=c++17', '-O3', '-fPIC', '-shared',
                        str(source), '-o', str(lib)], check=True)
    fn = ct.CDLL(str(lib)).render
    fn.argtypes = [ct.c_void_p, ct.c_int, ct.c_int, ct.c_int, ct.c_void_p]
    fn.restype = None
    return fn


class Rig:
    def __init__(self, scale=1):
        self.scale = scale
        self.renderer = native()
        az, el = map(math.radians, (34, 21))
        c, s = math.cos(az), math.sin(az)
        a, b = math.cos(el), math.sin(el)
        self.view = np.array([[s, c, 0], [b*c, -b*s, a], [a*c, -a*s, -b]])

    def draw(self, base, pan, camera):
        mats = np.ascontiguousarray(self.view @ np.stack((base, pan, camera)), dtype=np.float32)
        frame = np.empty((474, 754, 3), dtype=np.uint8)
        self.renderer(frame.ctypes.data, frame.shape[1], frame.shape[0], self.scale, mats.ctypes.data)
        return frame


class Sensor:
    """Re-create the seeded exposures, including blur history after a seek."""
    def __init__(self, log):
        self.log = log
        cfg = settings()
        self.camera = Camera(cfg, len(log['t'])*20, np.random.default_rng([7, 1]))
        if self.camera.period != 20 or (self.camera.w, self.camera.h) != (640, 480):
            raise ValueError('Replay expects the 50 Hz, 640 by 480 reference camera')

    def uv(self, i):
        pos = np.array([self.log[k][i] for k in ('north', 'east', 'down')])
        return self.camera.project(rotations(self.log, i)[2].T @ pos)

    def exposure(self, i):
        cam = self.camera
        cam.prev = self.uv(i-1) if i else None
        frame = cam.render(self.uv(i), i)
        detection = cam.detect(frame)
        centroid = None if detection is None else (
            detection[0]*cam.f+cam.cx, detection[1]*cam.f+cam.cy)
        return frame, centroid, bool(cam.drops[i])
