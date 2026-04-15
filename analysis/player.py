"""Split-screen renderer, local player and H.264 export."""
import subprocess
import time
import numpy as np
import cv2
from PIL import Image,ImageDraw
from .replay import (W,H,Scene,Rig,MODES,INK,WHITE,GRAY,ORANGE,TEAL,BLUE,label)
from plant.closed import ROOT
from plant.rotations import euler321,ry,rz


def load():
    with np.load(ROOT/'out'/'replay.npz') as data:
        return {m:{k.split('_',1)[1]:data[k] for k in data if k.startswith(m+'_')} for m in MODES}


class Player:
    def __init__(self,logs):
        self.logs=logs
        self.scene=Scene()
        self.rig=Rig()
        self.n=len(logs['aligned']['t'])
        self.chart=self.static()

    def static(self):
        im=Image.new('RGB',(W,H),WHITE)
        d=ImageDraw.Draw(im)
        d.rectangle((0,0,W,72),fill=INK)
        label(d,(32,36),'Moving marker  /  Two-axis gimbal',26,WHITE,True)
        label(d,(32,99),'01    MECHANISM',14,GRAY,True)
        label(d,(688,99),'02    CAMERA    /    RECONSTRUCTED VIEW',14,GRAY,True)
        label(d,(1247,99),'60° HFOV',14,GRAY,True,'rm')
        label(d,(32,579),'LOS error',18,INK,True)
        label(d,(32,606),'Degrees',14,GRAY)
        for y,s in [(573,'10'),(610,'1'),(647,'0.1'),(684,'0.01')]:
            label(d,(218,y),s,13,GRAY,False,'rm')
            d.line((228,y,1247,y),fill=(211,222,228))
        for i,m in enumerate(['camera','late','aligned']):
            name,color=MODES[m]
            d.line((244+i*267,552,265+i*267,552),fill=color,width=3)
            label(d,(273+i*267,552),name,14,color,True)
            e=self.logs[m]['los']
            pts=np.column_stack((np.linspace(228,1247,len(e)),610-37*np.log10(np.maximum(.01,e))))
            d.line([tuple(p) for p in pts],fill=color,width=2)
        for x in range(228,1247,10):
            d.line((x,621,x+5,621),fill=INK)
        label(d,(1247,552),'– –   0.5° goal',14,INK,True,'rm')
        for i in range(5):
            label(d,(round(228+1019*i/4),702),f'{i*self.n/200:.0f} s',13,GRAY,False,'mm')
        label(d,(32,677),'Log scale',13,GRAY)
        return np.array(im)

    def frame(self,i,mode):
        m=self.logs[mode]
        a=self.chart.copy()
        R=np.array(euler321(*(m[k][i] for k in ['roll','pitch','yaw'])))
        pan=R@rz(m['pan'][i])
        cam=pan@ry(m['tilt'][i])
        pos=np.array([m[k][i] for k in ['north','east','down']])
        a[116:536,32:656]=self.rig.draw(R,pan,cam)
        a[116:536,688:1248]=self.scene.view(cam,pos)
        im=Image.fromarray(a)
        d=ImageDraw.Draw(im)
        name,col=MODES[mode]
        label(d,(881,36),name,20,WHITE,True,'rm')
        label(d,(1247,36),f"SIMULATION     /     {m['t'][i]:05.2f} s",18,(166,219,217),True,'rm')
        for j,(key,title) in enumerate([('yaw','BASE YAW'),('pan','PAN JOINT'),('tilt','TILT JOINT')]):
            label(d,(51,149+57*j),title,12,GRAY,True)
            label(d,(51,172+57*j),f"{np.degrees(m[key][i]):+.1f}°",20,INK,True)
        label(d,(51,514),'Orange tab marks base forward',14,GRAY)
        age=m['age_ms'][i]
        status='OUT OF VIEW' if m['outside'][i] else ('NO FIX' if age<0 else
                'STALE' if age>150 else f'FRAME AGE   {int(age)} ms')
        d.rounded_rectangle((702,130,904,165),6,INK)
        label(d,(803,147),status,14,WHITE,True,'mm')
        d.rounded_rectangle((1047,476,1234,522),6,INK)
        label(d,(1061,499),'LOS',14,(171,198,212),True)
        label(d,(1221,499),f"{m['los'][i]:.3f}°",22,WHITE,True,'rm')
        x=round(228+1019*i/(self.n-1))
        d.line((x,562,x,684),fill=INK,width=2)
        y=round(610-37*np.log10(max(.01,m['los'][i])))
        d.ellipse((x-5,y-5,x+5,y+5),fill=col,outline=WHITE,width=2)
        return np.array(im)


def video(path):
    p=Player(load())
    p.rig=Rig(2)
    Image.fromarray(p.frame(640,'aligned')).save(ROOT/'out/figures/replay.png')
    args=['ffmpeg','-loglevel','error','-y','-f','rawvideo','-pix_fmt','rgb24','-s','1280x720',
          '-r','25','-i','-','-vcodec','libx264','-threads','2','-crf','17',
          '-pix_fmt','yuv420p','-movflags','+faststart',str(path)]
    with subprocess.Popen(args,stdin=subprocess.PIPE) as proc:
        for i in range(0,p.n,2):
            proc.stdin.write(p.frame(i,'aligned').tobytes())
    if proc.returncode:
        raise RuntimeError('video encode failed')


def play():
    p=Player(load())
    title='Gimbal    |    1 Aligned    2 Camera    3 Late    4 IMU    |    Space Pause    A/D Step    R Restart    Q Quit'
    cv2.namedWindow(title,cv2.WINDOW_NORMAL)
    cv2.resizeWindow(title,1152,648)
    state=[0,False]
    def seek(event,x,y,flags,param):
        if event==cv2.EVENT_LBUTTONDOWN or flags&cv2.EVENT_FLAG_LBUTTON:
            if y>545:
                state[:]=[round(np.clip((x-228)/1019,0,1)*(p.n-1)),True]
    cv2.setMouseCallback(title,seek)
    mode='aligned'
    last=time.perf_counter()
    previous=None
    while cv2.getWindowProperty(title,cv2.WND_PROP_VISIBLE)>=1:
        now=time.perf_counter()
        if not state[1]:
            state[0]=(state[0]+50*(now-last))%p.n
        last=now
        i=int(state[0])
        if previous!=(i,mode):
            cv2.imshow(title,cv2.cvtColor(p.frame(i,mode),cv2.COLOR_RGB2BGR))
            previous=(i,mode)
        k=cv2.waitKey(12)&255
        if k in (27,113):
            break
        if k==32:
            state[1]=not state[1]
        if 49<=k<=52:
            mode=list(MODES)[k-49]
        if k in (97,100):
            state[:]=[(i+(1 if k==100 else -1))%p.n,True]
        if k==114:
            state[0]=0
    cv2.destroyAllWindows()


if __name__=='__main__':
    play()

