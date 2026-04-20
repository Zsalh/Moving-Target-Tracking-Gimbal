"""Single-page data flow of the tested software."""
from matplotlib.patches import FancyBboxPatch
from .style import plt,save,BLUE,AQUA,ORANGE,MUTED,INK


def diagram():
    fig,a=plt.subplots(figsize=(11,5.8))
    a.set(xlim=(0,11),ylim=(0,6))
    a.axis('off')
    a.text(.1,5.62,'From image capture to motor torque',fontsize=18,weight='bold',color='#112e42')
    a.text(.1,5.22,'One controller runs on the host or in QEMU. The plant advances only after each reply.',fontsize=11,color=MUTED)
    def box(x,y,w,title,sub,color):
        a.add_patch(FancyBboxPatch((x,y),w,1.06,boxstyle='round,pad=0.04,rounding_size=0.08',
                                   facecolor=color+'0d',edgecolor=color,lw=1.25))
        a.text(x+.12,y+.78,title,color=color,weight='bold',fontsize=10)
        a.text(x+.12,y+.49,sub,color=INK,va='top',fontsize=9,linespacing=1.4)
    def arrow(x,y,x2,y2):
        a.annotate('',xy=(x2,y2),xytext=(x,y),arrowprops=dict(arrowstyle='-|>',color=MUTED,lw=1.2))
    box(.15,2.45,2.05,'Python plant','RK4 at 2 kHz\nBase, joints, marker',BLUE)
    box(2.87,3.53,2.13,'Camera at 50 Hz','Project and render\nOpenCV centroid',BLUE)
    box(2.87,1.42,2.13,'Mount IMU at 1 kHz','Body angular rate\nSpecific force',BLUE)
    box(5.84,3.53,2.18,'C++ ray estimator','Capture pose × ray\nPredict to current tick',AQUA)
    box(5.84,1.42,2.18,'C++ attitude history','Gyro integration\nGravity correction',AQUA)
    box(8.65,3.53,2.1,'Pointing at 100 Hz','Image error and\nrate feedforward',AQUA)
    box(8.65,1.42,2.1,'Rate PI at 1 kHz','Gyro feedback\nTorque saturation',AQUA)
    for y in [4.06,1.95]:
        arrow(2.23,2.98,2.83,y)
        arrow(5.05,y,5.8,y)
        arrow(8.06,y,8.61,y)
    arrow(6.93,2.53,6.93,3.49)
    arrow(9.7,3.49,9.7,2.53)
    a.text(5.41,4.23,'40 ms',ha='center',fontsize=8,color=MUTED)
    a.text(7.06,2.98,'128 poses',fontsize=8,color=MUTED)
    a.plot([9.7,9.7,1.16],[1.38,.8,.8],color=MUTED,lw=1.2)
    arrow(1.16,.8,1.16,2.41)
    a.text(5.5,.9,'Pan and tilt torques held for two RK4 steps',ha='center',color=MUTED,fontsize=10)
    a.text(.15,.18,'Independent scoring',color=ORANGE,weight='bold',fontsize=10)
    a.text(2.38,.18,'World geometry gives the true angular error and visibility at every tick, including missed detections.',fontsize=9)
    save(fig,'architecture.png')
