"""Deterministic scorecards. Host timings are stored separately from scored quantities."""
import csv
import json
import platform
import subprocess
from pathlib import Path

import cv2
import numpy as np
from plant.closed import ROOT, MODES, simulate, metrics
from plant.sensors import imu_noise
from .style import plt, save, AQUA, ORANGE, MUTED, BLUE, INK, GRID
from .trials import score

OUT=ROOT/'out'


def table(path,rows):
    with path.open('w',newline='') as f:
        w=csv.DictWriter(f,rows[0].keys())
        w.writeheader()
        w.writerows(rows)


def experiments(cfg):
    OUT.mkdir(exist_ok=True)
    replay={}
    rows=[]
    logs={}
    for mode in MODES[:4]:
        d=simulate(cfg,mode=mode)
        logs[mode]=d
        rows.append(dict(case='track',mode=mode,**score(cfg,d)))
        for k in 't roll pitch yaw pan tilt north east down los age_ms outside'.split():
            replay[mode+'_'+k]=d[k][::20]
        np.savez_compressed(OUT/(mode+'.npz'),**d)
    np.savez_compressed(OUT/'replay.npz',**replay)
    for case in ['step','hold','outage','exit']:
        d=simulate(cfg,case,duration=5)
        logs[case]=d
        rows.append(dict(case=case,mode='aligned',**score(cfg,d)))
        np.savez_compressed(OUT/(case+'.npz'),**d)
    table(OUT/'scores.csv',rows)
    d=logs['step']
    az=np.degrees(d['pan'][1000:])
    first=lambda x: int(np.flatnonzero(az>=x)[0])
    timing=logs['aligned']['host_ns']/1000
    info=dict(rise_10_90_ms=first(4.5)-first(.5),cross_90_ms=first(4.5),
              overshoot_pct=float(20*(az.max()-5)),
              settled_half_degree_ms=int(np.flatnonzero(d['los'][1000:]>.5)[-1]+1),
              host_call_us_p50_p95_max=np.percentile(timing,[50,95,100]).tolist(),
              platform=platform.platform(),python=platform.python_version(),numpy=np.__version__,
              opencv=cv2.__version__,compiler=subprocess.check_output(['g++','--version'],text=True).splitlines()[0])
    info.update(allan(cfg))
    (OUT/'details.json').write_text(json.dumps(info,indent=2))
    print(json.dumps(info,indent=2))
    delay=[]
    for lag in [0,20,40,60,80,100]:
        for mode in ('late','aligned'):
            c={**cfg,'camera':{**cfg['camera'],'delay_ms':lag}}
            d=simulate(c,mode=mode,duration=5)
            delay.append(dict(delay_ms=lag,mode=mode,**score(cfg,d)))
    table(OUT/'delay.csv',delay)
    plot_cases(logs,delay)


def allan(cfg):
    y=np.degrees(imu_noise(cfg,600000,np.random.default_rng(30))[:,2])
    sums=np.r_[0.,np.cumsum(y)]
    m=np.unique(np.geomspace(1,30000,55).astype(int))
    tau=m*.001
    adev=np.array([np.sqrt(.5*np.mean(((sums[2*k:]-2*sums[k:-k]+sums[:-2*k])/k)**2)) for k in m])
    c=cfg['imu']
    white=c['gyro_deg_s_sqrt_hz']/np.sqrt(2*tau)
    walk=c['walk_deg_s_sqrt_s']*np.sqrt(tau/3)
    table(OUT/'allan.csv',[dict(tau_s=t,adev_deg_s=a,white_deg_s=w,walk_deg_s=b)
                           for t,a,w,b in zip(tau,adev,white,walk)])
    fig,a=plt.subplots(figsize=(7.4,3.5))
    a.loglog(tau,adev,color=BLUE,label='Simulated gyro z')
    a.loglog(tau,white,'--',color=MUTED,label='White noise')
    a.loglog(tau,walk,'--',color=ORANGE,label='Bias random walk')
    a.set(title='Stationary mount   /   600 s at 1 kHz',xlabel='Averaging time (s)',
          ylabel='Overlapping Allan deviation (°/s)')
    a.legend(ncol=3,loc='upper center')
    a.set_ylim(5e-5,.18)
    fig.tight_layout()
    save(fig,'allan.png')
    return dict(estimated_mdps_sqrt_hz=float(np.median(adev[tau<.03]*np.sqrt(2*tau[tau<.03]))*1000))


def plot_cases(d,delay):
    fig,ax=plt.subplots(2,2,figsize=(11,6.1))
    for m,col,name in [('late',ORANGE,'Uncompensated'),('camera',BLUE,'Camera only'),
                       ('aligned',AQUA,'Time-aligned')]:
        a=ax[0,0]
        a.plot(d[m]['t'],d[m]['los'],color=col,label=name,lw=1)
        a=ax[0,1]
        a.plot(d[m]['t'],d[m]['los'],color=col,lw=.9)
    for a in ax[0]:
        a.axhline(.5,color=INK,ls='--',lw=1)
        a.set(xlabel='Time (s)',ylabel='LOS error (°)')
    ax[0,0].set(xlim=(0,1),title='Acquisition from the initial heading')
    ax[0,0].legend()
    ax[0,1].set(xlim=(1,6),yscale='log',ylim=(.001,10),title='Tracking after 1 s   /   dashed line at 0.5°')
    a=ax[1,0]
    for m,col in [('late',ORANGE),('aligned',AQUA)]:
        vals=[r for r in delay if r['mode']==m]
        a.semilogy([r['delay_ms'] for r in vals],[r['rms_deg'] for r in vals],'o-',color=col)
    a.axhline(.5,color=INK,ls='--',lw=1)
    a.set(title='Same gains, different camera delay',xlabel='Delay (ms)',ylabel='RMS from 1 to 5 s (°)')
    a=ax[1,1]
    a.plot(d['outage']['t'],d['outage']['los'],color=AQUA)
    a.axvspan(2,2.6,color=ORANGE,alpha=.16,label='Image blackout')
    a.axhline(.5,color=INK,ls='--',lw=1)
    a.set(xlim=(1.8,3.1),ylim=(0,1.15),xlabel='Time (s)',ylabel='LOS error (°)',title='Recovery after a 600 ms camera outage')
    a.legend()
    fig.tight_layout(pad=1.6)
    save(fig,'tracking.png')


def summarize(folder,figure=False):
    data=[]
    for file in ['trials.csv','search.csv']:
        with (folder/file).open() as f:
            data.extend(csv.DictReader(f))
    grouped={m:[r for r in data if r['mode']==m] for m in ('camera','late','aligned','search')}
    rows=[]
    for m,group in grouped.items():
        if not group:
            continue
        def val(key):
            return np.array([float(r[key]) for r in group])
        e=val('rms_deg')
        rows.append(dict(mode=m,n=len(group),pass_rms=sum(e<.5),pass_p95=sum(val('p95_deg')<.5),
                         pass_peak=sum(val('peak_deg')<.5),pass_full_rms=sum(val('full_rms_deg')<.5),
                         median_rms=np.median(e),p95_rms=np.percentile(e,95),max_rms=max(e),
                         median_p95=np.median(val('p95_deg')),median_full_rms=np.median(val('full_rms_deg')),
                         outside_runs=sum(val('outside_s')>0),outside_s=sum(val('outside_s')),
                         stale_s=sum(val('stale_s')),full_outside_s=sum(val('full_outside_s'))))
    table(folder/'summary.csv',rows)
    if figure:
        fig,ax=plt.subplots(1,2,figsize=(10,3.7))
        for m,col,name in [('aligned',BLUE,'Wait for marker'),('search',AQUA,'Startup sweep')]:
            group=grouped[m]
            x=np.arange(1,len(group)+1)*100/len(group)
            for a,k in zip(ax,['rms_deg','full_rms_deg']):
                a.semilogx(sorted(float(r[k]) for r in group),x,color=col,label=name)
        for a,title in zip(ax,['After the first second','Including acquisition']):
            a.axvline(.5,ls='--',color=INK,lw=1)
            a.set(title=title,ylabel='Runs at or below error (%)',xlabel='Trial RMS error (°)   /   dashed line at 0.5°',ylim=(0,102))
            a.legend(loc='lower right')
        fig.tight_layout(pad=1.5)
        save(fig,'acquisition.png')
