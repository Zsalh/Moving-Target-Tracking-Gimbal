"""Instrument replay and video export for the reference marker experiment."""
import csv
import subprocess
import time

import cv2
import numpy as np
from PIL import Image, ImageDraw

from .replay import (W, H, BG, PANEL, LINE, TEXT, MUTED, GREEN, AMBER, MODES,
                     Rig, Sensor, rotations, label)
from plant.closed import ROOT

TAB_X = 519
TAB_W = 190
LEFT, RIGHT = 111, 1112
TOP, BOTTOM = 698, 850
SECONDS = 20


def load():
    with np.load(ROOT/'out/replay.npz') as data:
        return {m: {key.split('_', 1)[1]: data[key] for key in data if key.startswith(m+'_')}
                for m in MODES}


def reference_scores():
    # Match fresh local logs to fresh metrics, distributed logs to reference metrics.
    path = ROOT/'out/scores.csv'
    if not path.is_file():
        path = ROOT/'docs/scores.csv'
    with path.open(newline='') as f:
        return {r['mode']: (float(r['rms_deg']), float(r['p95_deg']))
                for r in csv.DictReader(f) if r['case'] == 'track'}


def level(angle):
    return BOTTOM - (np.log10(np.clip(angle, .01, 50))+2)*(BOTTOM-TOP)/np.log10(5000)


def clock(t):
    return f'{int(t//60):02d}:{t%60:05.2f}'


class Player:
    def __init__(self, logs):
        self.logs = logs
        self.rig = Rig()
        self.n = len(logs['aligned']['t'])
        self.sensors = {m: Sensor(log) for m, log in logs.items()}
        self.scores = reference_scores()
        self.chart = self.static()

    def static(self):
        im = Image.new('RGB', (W, H), BG)
        d = ImageDraw.Draw(im)
        # Header, two observation panels and comparison strip.
        d.line((32, 80, 1568, 80), LINE)
        d.arc((35, 25, 64, 54), 120, 410, GREEN, width=3)
        d.line((42, 46, 60, 28), GREEN, 2)
        d.ellipse((46, 36, 53, 43), GREEN)
        label(d, (81, 39), 'Gimbal tracking', 26, TEXT, 'bold')
        label(d, (342, 41), 'SIMULATION', 15, MUTED, 'mono')
        for x, right in [(32, 785), (804, 1567)]:
            d.rectangle((x, 98, right, 619), PANEL)
            d.line((x, 145, right, 145), LINE)
        label(d, (52, 122), 'Mount attitude', 19, TEXT, 'bold')
        label(d, (765, 122), 'TWO AXES    /    NED', 15, MUTED, 'mono', 'rm')
        label(d, (826, 122), 'Synthetic camera', 19, TEXT, 'bold')
        label(d, (1547, 122), '640 × 480    /    50 Hz    /    60° HFOV', 15, MUTED, 'mono', 'rm')
        d.rectangle((32, 638, 1140, 883), PANEL)
        d.rectangle((1158, 638, 1567, 883), PANEL)
        label(d, (52, 666), 'Line-of-sight error', 19, TEXT, 'bold')
        label(d, (296, 667), 'DEGREES   /   LOG', 14, MUTED, 'mono')
        label(d, (1116, 667), '0.5° goal', 15, '#e0e7f0', 'regular', 'rm')
        for j in range(4):
            d.line((992+j*10, 667, 997+j*10, 667), '#d1dae6', 2)
        for val in [10, 1, .1, .01]:
            y = round(level(val))
            label(d, (95, y), str(val), 15, MUTED, 'mono', 'rm')
            d.line((LEFT, y, RIGHT, y), LINE)
        for t in range(0, SECONDS+1, 2):
            x = round(LEFT+(RIGHT-LEFT)*t/SECONDS)
            d.line((x, TOP, x, BOTTOM), '#202d38')
            label(d, (x, 868), f'{t} s', 14, MUTED, 'mono', 'mm')
        y = round(level(.5))
        for j in range(LEFT, RIGHT, 10):
            d.line((j, y, j+5, y), '#c6d0dc')
        label(d, (1179, 666), 'Tracking results', 19, TEXT, 'bold')
        label(d, (1547, 667), '1–20 s', 16, MUTED, 'mono', 'rm')
        for x, text in [(1179, 'MODE'), (1440, 'RMS'), (1547, 'P95')]:
            label(d, (x, 704), text, 14, MUTED, 'mono', 'lm' if x==1179 else 'rm')
        d.line((1179, 719, 1547, 719), LINE)
        for j, (mode, (name, color)) in enumerate(MODES.items()):
            y = 742+j*38
            d.line((1181, y, 1196, y), color, 3)
            label(d, (1206, y), name, 16, TEXT)
            for x, val in zip((1440, 1547), self.scores[mode]):
                label(d, (x, y), f'{val:.3f}°', 16, TEXT, 'mono', 'rm')
        return im

    def plot(self, active):
        im = self.chart.copy()
        d = ImageDraw.Draw(im)
        for j, (m, (name, color)) in enumerate(MODES.items()):
            x = TAB_X+TAB_W*j
            on = m == active
            if on:
                d.rounded_rectangle((x, 18, x+TAB_W-8, 62), 5, '#1d2c37')
                d.line((x, 63, x+TAB_W-8, 63), color, 2)
            label(d, (x+11, 40), str(j+1), 15, color, 'mono')
            label(d, (x+33, 40), name, 16, TEXT if on else MUTED)
        # Each series uses exactly the saved 20 ms samples. Emphasize the selection.
        layer = np.zeros((3*(BOTTOM-TOP+3), 3*(RIGHT-LEFT+3), 4), np.uint8)
        for m in sorted(MODES, key=lambda m: m == active):
            x = self.logs[m]['t']*(RIGHT-LEFT)/SECONDS
            y = level(self.logs[m]['los'])-TOP
            color = tuple(bytes.fromhex(MODES[m][1][1:]))
            points = np.rint(3*np.column_stack([x, y])).astype('int32')
            cv2.polylines(layer, [points], False, color+(255 if m==active else 153,),
                          6 if m==active else 4, cv2.LINE_AA)
        overlay = Image.fromarray(layer).resize((RIGHT-LEFT+3, BOTTOM-TOP+3), Image.Resampling.LANCZOS)
        im.paste(overlay, (LEFT, TOP), overlay)
        return im

    def sensor_view(self, im, d, i, mode):
        sensor = self.sensors[mode]
        frame, centroid, dropped = sensor.exposure(i)
        # Display the current exposure. Only the controller's last accepted
        # capture timestamp contributes to "Fix age".
        x, y, width, height = 826, 166, 544, 408
        im.paste(Image.fromarray(cv2.resize(frame, (width, height), interpolation=cv2.INTER_AREA)), (x, y))
        cx, cy = x+width//2, y+height//2
        d.rectangle((x-1, y-1, x+width, y+height), outline='#394854')
        for j in range(-3, 4):
            if j:
                d.line((cx+j*68, cy-4, cx+j*68, cy+4), '#637582')
                if abs(j)<3:
                    d.line((cx-4, cy+j*68, cx+4, cy+j*68), '#637582')
        for s in (-1, 1):
            d.line((cx+s*12, cy, cx+s*40, cy), '#d7e1ea')
            d.line((cx, cy+s*12, cx, cy+s*40), '#d7e1ea')
        label(d, (x+16, y+23), f'FRAME   {i:04d}', 14, MUTED, 'mono')
        label(d, (x+width-16, y+23), 'DROPPED' if dropped else ('DETECTED' if centroid else 'NO DETECTION'),
              14, AMBER if dropped or not centroid else GREEN, 'mono', 'rm')
        # Enlarged measurement plane around the principal point.
        mx, my = 1469, 264
        label(d, (mx, 177), 'CENTROID', 14, MUTED, 'mono', 'mm')
        d.ellipse((mx-62, my-62, mx+62, my+62), fill=BG, outline='#445566')
        for h in (-1, 1):
            d.line((mx+h*5, my, mx+h*68, my), '#4a5966')
            d.line((mx, my+h*5, mx, my+h*68), '#4a5966')
        d.ellipse((mx-46, my-46, mx+46, my+46), outline='#778c9c')
        du = dv = None
        if centroid is not None:
            du, dv = centroid[0]-sensor.camera.cx, centroid[1]-sensor.camera.cy
            px, py = round(cx+du*width/640), round(cy+dv*height/480)
            if x+16<=px<x+width-16 and y+16<=py<y+height-16:
                for sx in (-1, 1):
                    for sy in (-1, 1):
                        d.line([(px+sx*8, py+sy*15), (px+sx*15, py+sy*15),
                                (px+sx*15, py+sy*8)], GREEN, 2)
            r = np.hypot(du, dv)
            scale = min(46/(sensor.camera.f*np.tan(np.deg2rad(.5))), 62/max(r, 1e-6))
            u, v = round(mx+du*scale), round(my+dv*scale)
            d.ellipse((u-5, v-5, u+5, v+5), GREEN if r*scale<61.99 else AMBER)
        label(d, (mx, 348), 'Inner ring  0.5°', 14, MUTED, 'regular', 'mm')
        age = self.logs[mode]['age_ms'][i]
        fmt = lambda v: '—' if v is None else f'{v:+.2f} px'
        for j, (name, val) in enumerate([
                ('Horizontal', fmt(du)), ('Vertical', fmt(dv)),
                ('Fix age', '—' if age<0 else f'{age:.0f} ms')]):
            py = 394+66*j
            label(d, (1394, py), name.upper(), 14, MUTED, 'mono')
            label(d, (1394, py+26), val, 20, TEXT, 'mono')
        label(d, (826, 598), 'Current exposure', 15, MUTED)
        label(d, (1370, 598), '40 ms delivery delay', 15, MUTED, 'regular', 'rm')

    def frame(self, i, mode, interactive=False, paused=False):
        if getattr(self, 'selection', None) != mode:
            self.backdrop = self.plot(mode)
            self.selection = mode
        im = self.backdrop.copy()
        d = ImageDraw.Draw(im)
        m = self.logs[mode]
        t = m['t'][i]
        col = MODES[mode][1]
        label(d, (1438, 40), clock(t), 22, TEXT, 'mono', 'rm')
        label(d, (1548, 41), '/  20 s', 18, MUTED, 'mono', 'rm')
        if interactive:
            if paused:
                d.polygon([(1281, 32), (1281, 48), (1294, 40)], fill=TEXT)
            else:
                for a in [1280, 1289]:
                    d.rectangle((a, 32, a+3, 48), fill=TEXT)
        im.paste(Image.fromarray(self.rig.draw(*rotations(m, i))), (32, 146))
        for j, (key, title) in enumerate([('yaw', 'BASE YAW'), ('pan', 'PAN'), ('tilt', 'TILT')]):
            y = 186+j*71
            label(d, (56, y), title, 15, MUTED, 'mono')
            label(d, (56, y+27), f'{np.degrees(m[key][i]):+.2f}°', 21, TEXT, 'mono')
        label(d, (56, 538), 'LOS ERROR', 15, MUTED, 'mono')
        label(d, (56, 575), f"{m['los'][i]:.3f}°", 28, col, 'mono')
        self.sensor_view(im, d, i, mode)
        x = round(LEFT+(RIGHT-LEFT)*t/SECONDS)
        d.line((x, TOP, x, BOTTOM), '#f4f8fb', 1)
        y = round(level(m['los'][i]))
        d.ellipse((x-5, y-5, x+5, y+5), col, BG, 2)
        return np.asarray(im)


def video(path):
    player = Player(load())
    player.rig = Rig(2)
    Image.fromarray(player.frame(640, 'aligned')).save(ROOT/'out/figures/replay.png')
    args = ['ffmpeg', '-loglevel', 'error', '-y', '-f', 'rawvideo', '-pix_fmt', 'rgb24',
            '-s', f'{W}x{H}', '-r', '25', '-i', '-', '-vcodec', 'libx264', '-threads', '2',
            '-crf', '16', '-pix_fmt', 'yuv420p', '-movflags', '+faststart', str(path)]
    with subprocess.Popen(args, stdin=subprocess.PIPE) as proc:
        for i in range(0, player.n, 2):
            proc.stdin.write(player.frame(i, 'aligned').tobytes())
    if proc.returncode:
        raise RuntimeError('Video encode failed')


class Controls:
    def __init__(self, n):
        self.n, self.i, self.paused, self.mode = n, 0., False, 'aligned'

    def mouse(self, event, x, y, flags, param):
        if event == cv2.EVENT_LBUTTONDOWN and 16<=y<=65:
            tab = (x-TAB_X)//TAB_W
            if 0<=tab<4:
                self.mode = list(MODES)[tab]
            elif 1278<=x<=1555:
                self.paused = not self.paused
        if event == cv2.EVENT_LBUTTONDOWN or flags & cv2.EVENT_FLAG_LBUTTON:
            if TOP-10<=y<=BOTTOM+26 and LEFT-10<=x<=RIGHT+10:
                self.i = round(np.clip((x-LEFT)/(RIGHT-LEFT)*self.n, 0, self.n-1))
                self.paused = True

    def key(self, k):
        if k==32:
            self.paused = not self.paused
        elif 49<=k<=52:
            self.mode = list(MODES)[k-49]
        elif k in (97, 100):
            self.i = (int(self.i)+(1 if k==100 else -1))%self.n
            self.paused = True
        elif k==114:
            self.i = 0


def play():
    player = Player(load())
    title = 'Gimbal tracking    |    Space   Pause     A / D   Step     R   Restart     Q   Quit'
    cv2.namedWindow(title, cv2.WINDOW_NORMAL)
    cv2.resizeWindow(title, 1280, 720)
    state = Controls(player.n)
    cv2.setMouseCallback(title, state.mouse)
    last = time.perf_counter()
    previous = None
    while cv2.getWindowProperty(title, cv2.WND_PROP_VISIBLE)>=1:
        now = time.perf_counter()
        if not state.paused:
            state.i = (state.i+50*(now-last))%state.n
        last = now
        current = (int(state.i), state.mode, state.paused)
        if previous != current:
            frame = player.frame(current[0], state.mode, True, state.paused)
            cv2.imshow(title, cv2.cvtColor(frame, cv2.COLOR_RGB2BGR))
            previous = current
        k = cv2.waitKey(5 if not state.paused else 20)&255
        if k in (27, 113):
            break
        state.key(k)
    cv2.destroyAllWindows()


if __name__ == '__main__':
    play()
