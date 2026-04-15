"""Render the logged geometry. The illustrated world never enters the sensor path."""
from functools import lru_cache
import math
from pathlib import Path
import subprocess
import time

import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont
from matplotlib import get_data_path
from plant.closed import ROOT
from plant.rotations import euler321, ry, rz

W,H = 1280,720
INK=(18,36,52)
GRAY=(84,106,121)
WHITE=(251,253,254)
TEAL=(0,130,120)
BLUE=(34,110,205)
ORANGE=(215,82,34)
MODES = {'aligned':('Time-aligned fusion',TEAL),'camera':('Camera only',BLUE),
         'late':('Uncompensated fusion',ORANGE),'imu':('Gyro hold',GRAY)}


@lru_cache(None)
def font(size,bold):
    name='DejaVuSans'+('-Bold' if bold else '')+'.ttf'
    return ImageFont.truetype(str(Path(get_data_path())/'fonts/ttf'/name),size)


def label(draw,pos,text,size=16,color=INK,bold=False,anchor='lm'):
    draw.text(pos,text,font=font(size,bold),fill=color,anchor=anchor)


def panorama():
    # Cylindrical landscape in azimuth and tangent elevation.
    rng=np.random.default_rng(84)
    a=np.arange(4096)*2*np.pi/4096
    rows=np.arange(1200)[:,None,None]
    img=np.empty((1200,4096,3),np.uint8)
    img[:]=np.array([83,158,200])+np.clip(rows/600,0,1)*[164,83,54]
    for k,col in enumerate([(172,196,204),(135,172,183),(85,139,148),(44,105,111)]):
        y=600-70+26*k+sum((22-j*4)*np.sin(a*(10+j*9)+rng.random()*6) for j in range(5))
        y+=np.interp(np.arange(len(a)),np.arange(0,len(a),8),rng.normal(0,4,len(a)//8))
        poly=np.column_stack((np.arange(len(a)),y))
        cv2.fillPoly(img,[np.int32(np.vstack((poly,[4095,1199],[0,1199])))],col,cv2.LINE_AA)
    img[610:]=[114,176,185]
    for _ in range(2800):
        x,y=rng.integers(0,4096),rng.integers(611,930)
        cv2.line(img,(int(x),int(y)),(int(x)+int(rng.integers(1,33)),int(y)),
                 (147,202,205) if x%2 else (96,158,176))
    for k,col in enumerate([(82,137,110),(34,102,91),(26,78,76)]):
        y=689+60*k+44*np.sin(a*9+k)+13*np.cos(a*25)
        for x in range(0,4096,5):
            v=int(y[x])
            h=int(rng.integers(7,24)*(k+1))
            cv2.fillConvexPoly(img,np.int32([[x-7,v],[x,v-h],[x+7,v]]),col,cv2.LINE_AA)
        cv2.fillPoly(img,[np.int32(np.vstack((np.column_stack((np.arange(len(a)),y)),
                                              [4095,1199],[0,1199])))],col)
    return img


class Scene:
    def __init__(self):
        self.map=panorama()
        v,u=np.mgrid[:420,:560].astype(np.float32)
        self.f=280/math.tan(math.pi/6)
        self.rays=np.stack((np.ones_like(u),(u-279.5)/self.f,(v-209.5)/self.f),axis=-1)

    def view(self,R,pos):
        # Fixed world panorama reprojected along each camera ray.
        x,y,z=cv2.transform(self.rays,R.astype('float32')).transpose(2,0,1)
        mag,angle=cv2.cartToPolar(x,y)
        view=cv2.remap(self.map,angle*(4096/(2*np.pi)),600+652*z/mag,
                       cv2.INTER_LINEAR,borderMode=cv2.BORDER_WRAP)
        x,y,z=R.T@pos
        if x>0:
            center=(round(279.5+self.f*y/x),round(209.5+self.f*z/x))
            for radius,col in [(7,WHITE),(6,(242,75,24)),(2,(255,199,84))]:
                cv2.circle(view,center,radius,col,-1,cv2.LINE_AA)
        for sx in [-1,1]:
            for sy in [-1,1]:
                p=(280+sx*19,210+sy*19)
                for col,width in [(INK,3),(WHITE,1)]:
                    cv2.polylines(view,[np.int32([(p[0]-sx*8,p[1]),p,(p[0],p[1]-sy*8)])],
                                  False,col,width,cv2.LINE_AA)
        return view


def cylinder(axis,center,r,length,col,n=32):
    basis=np.roll(np.eye(3),axis+1,axis=0)
    a=np.arange(n)*2*np.pi/n
    ring=(np.outer(np.cos(a),basis[1])+np.outer(np.sin(a),basis[2]))*r+center
    v=basis[0]*length/2
    # Axis indices 0, 1 and 2 correspond to NED z, y and x.
    return [(ring+v,col),((ring-v)[::-1],col)]+[
        (np.array([ring[i-1]-v,ring[i]-v,ring[i]+v,ring[i-1]+v]),col) for i in range(n)]


def box(c,d,col):
    v=np.array([[i,j,k] for i in [-.5,.5] for j in [-.5,.5] for k in [-.5,.5]])*d+c
    return [(v[p],col) for p in [[0,1,3,2],[4,6,7,5],[0,4,5,1],[2,3,7,6],[0,2,6,4],[1,5,7,3]]]


def make_rig():
    dark=(37,58,76)
    metal=(121,155,171)
    ivory=(224,232,234)
    aqua=(27,194,166)
    base=cylinder(0,[0,0,1.23],1.33,.17,dark,48)
    base+=cylinder(0,[0,0,1.11],1.29,.07,metal,48)
    base+=box([1.28,0,1.06],[.34,.14,.09],(255,118,43))
    pan=cylinder(0,[0,0,.93],.82,.26,dark)
    pan+=cylinder(0,[0,0,.88],.835,.065,aqua)
    pan+=box([0,0,.76],[.48,1.81,.17],metal)
    for s in [-1,1]:
        pan+=box([0,s*.81,.33],[.48,.2,.93],ivory)
        pan+=cylinder(1,[0,s*.83,0],.34,.34,dark)
        pan+=cylinder(1,[0,s*1.02,0],.24,.06,metal)
        pan+=cylinder(1,[0,s*1.06,0],.12,.04,aqua)
    cam=box([-.10,0,0],[.94,1.23,.86],ivory)
    cam+=box([-.53,0,0],[.14,1.27,.89],dark)
    for x,r,l,col in [(.48,.42,.29,dark),(.63,.404,.07,metal),(.76,.39,.21,dark),
                      (.87,.372,.05,aqua),(.92,.35,.065,dark),(.96,.28,.03,(15,32,50)),
                      (.987,.21,.03,(38,91,127)),(1.01,.14,.022,(13,40,68))]:
        cam+=cylinder(2,[x,0,0],r,l,col)
    cam+=cylinder(2,[1.03,-.073,-.11],.056,.01,(164,226,240),12)
    return base,pan,cam


class Rig:
    def __init__(self,scale=1):
        self.scale=scale
        self.view=np.array([[.7071,.7071,0],[.322,-.322,.89],[.63,-.63,-.455]])
        self.parts=[]
        for faces in make_rig():
            # Use fixed camera, orthographic projection and a software depth buffer.
            triangles=[]
            for v,c in faces:
                for k in range(1,len(v)-1):
                    triangles.append((v[[0,k,k+1]],c))
            self.parts.append((np.array([v for v,c in triangles]),np.array([c for v,c in triangles])))

    def draw(self,base,pan,cam):
        frame=np.full((420,624,3),[231,238,241],np.uint8)
        for x in range(-650,1300,66):
            for sign in [-1,1]:
                cv2.line(frame,(x,0),(x+sign*922,420),(214,226,231),1,cv2.LINE_AA)
        cv2.ellipse(frame,(310,326),(179,77),0,0,360,(203,217,223),-1,cv2.LINE_AA)
        scale=self.scale
        if scale>1:
            frame=cv2.resize(frame,None,fx=scale,fy=scale)
        depth=np.full(frame.shape[:2],-1e4,np.float32)
        for (mesh,colors),R in zip(self.parts,[base,pan,cam]):
            v=((mesh@(self.view@R).T)*132+[312,158,0])*scale
            normals=np.cross(v[:,1]-v[:,0],v[:,2]-v[:,0])
            normals/=np.linalg.norm(normals,axis=1)[:,None]
            light=.68+.42*np.maximum(0,normals@[-.32,-.72,.61])
            shades=np.minimum(255,colors*light[:,None]).astype('uint8')
            for tri,color,n in zip(v,shades,normals):
                if n[2]<=.002:
                    continue
                x,y,w,h=cv2.boundingRect(tri[:,:2].astype('float32'))
                if x<0 or y<0 or x+w>624*scale or y+h>420*scale:
                    continue
                mask=np.zeros((h,w),np.uint8)
                cv2.fillConvexPoly(mask,np.int32(np.rint(tri[:,:2]-[x,y])),1)
                a,b,c=tri[0]
                z=c-((np.arange(w,dtype='f')+x-a)*n[0]+(np.arange(h,dtype='f')[:,None]+y-b)*n[1])/n[2]
                roi=depth[y:y+h,x:x+w]
                take=(mask>0)&(z>roi)
                roi[take]=z[take]
                frame[y:y+h,x:x+w][take]=color
        return cv2.resize(frame,(624,420),interpolation=cv2.INTER_AREA) if scale>1 else frame



