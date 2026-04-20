"""Build and exercise the two-axis simulator. Run from any working directory."""
import argparse
import os
import subprocess
import sys
from pathlib import Path

ROOT=Path(__file__).resolve().parent
os.chdir(ROOT)
for k in ['OMP_NUM_THREADS','OPENBLAS_NUM_THREADS','MKL_NUM_THREADS']:
    os.environ[k]='1'


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--test',action='store_true',help='stop after building and running regression tests')
    p.add_argument('--video',action='store_true',help='render a 20 s MP4 with FFmpeg')
    p.add_argument('--study',action='store_true',help='repeat all 1,600 randomized runs under out/')
    p.add_argument('--all',action='store_true',help='include study and MP4')
    p.add_argument('--play',action='store_true',help='open interactive replay when finished')
    args=p.parse_args()
    from plant.closed import settings, build
    build()
    subprocess.run([sys.executable,'tests/test_plant.py'],check=True)
    subprocess.run([sys.executable,'-m','unittest','discover','-s','tests','-p','closed_tests.py','-v'],check=True)
    if args.test:
        return
    from analysis.report import experiments, summarize
    from analysis.trials import study
    from analysis.player import video,play,Player,load
    from analysis.replay import Rig
    from PIL import Image
    from analysis.diagram import diagram
    cfg=settings()
    experiments(cfg)
    diagram()
    from analysis.evidence import evidence
    evidence()
    if args.study or args.all:
        for folder,start,n,paired in [('validation',cfg['study']['first_seed'],cfg['study']['trials'],cfg['study']['paired']),
                                      ('check',2001,100,100)]:
            dest=ROOT/'out'/folder
            cfg['study']['first_seed']=start
            for sweep in (False,True):
                study(cfg,n,paired,dest,sweep)
            summarize(dest,folder=='validation')
    if args.video or args.all:
        video(ROOT/'out/gimbal.mp4')
    else:
        player=Player(load())
        player.rig=Rig(2)
        Image.fromarray(player.frame(640,'aligned')).save(ROOT/'out/figures/replay.png')
    print('Wrote scores, logs and figures under out/.')
    if args.play:
        play()


if __name__=='__main__':
    main()

