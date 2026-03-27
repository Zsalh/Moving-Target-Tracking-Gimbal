"""Show the detector input and inspect both startup-sweep failures."""
import numpy as np
from .style import plt, save, BLUE, AQUA, MUTED, ORANGE
from plant.closed import ROOT, settings, simulate
from plant.sensors import Camera


def evidence():
    cfg=settings()
    with np.load(ROOT/'out/aligned.npz') as d:
        cam=Camera(cfg,len(d['t']),np.random.default_rng([7,1]))
        fig,ax=plt.subplots(1,3,figsize=(10,3))
        selected={0:0,100:1,300:2}
        for tick in range(0,320,20):
            ray=(1,np.tan(np.radians(d['ex'][tick])),-np.tan(np.radians(d['ey'][tick])))
            frame=cam.render(cam.project(ray),tick//20)
            if tick not in selected:
                continue
            received=tick+cam.delay
            offsets=cam.detect(frame)
            if not cam.drops[tick//20]:
                np.testing.assert_allclose(offsets,[d['detected_x'][received],d['detected_y'][received]],atol=1e-8)
            a=ax[selected[tick]]
            a.grid(False)
            a.imshow(frame,cmap='gray',vmin=0,vmax=255)
            a.set(title=f"{tick} ms     /     {d['los'][tick]:.2f}° off center",xticks=[],yticks=[])
            a.scatter([cam.cx+cam.f*offsets[0]],[cam.cy+cam.f*offsets[1]],s=240,ec=ORANGE,fc='none')
            a.scatter([cam.cx],[cam.cy],marker='+',s=60,c=AQUA)
        fig.tight_layout()
        save(fig,'centroid.png')

    fig,ax=plt.subplots(1,2,figsize=(10,3.4))
    for a,seed in zip(ax,[1127,1293]):
        for mode,color,name in [('aligned',BLUE,'Wait for marker'),('search',AQUA,'Startup sweep')]:
            d=simulate(cfg,'trial',mode,seed,4)
            a.plot(d['t'],d['ex'],color=color,label=name)
        a.axhspan(-30,30,color=MUTED,alpha=.08)
        a.axvline(1,color=MUTED,ls='--',lw=1)
        a.set(xlim=(0,4),ylim=(-5,100),title=f"Seed {seed}    /    starts {d['ex'][0]:.2f}° right",
              xlabel='Time (s)',ylabel='Horizontal marker offset (°)')
        a.legend(loc='upper right')
    fig.tight_layout(pad=1.5)
    save(fig,'failures.png')


if __name__=='__main__':
    evidence()
