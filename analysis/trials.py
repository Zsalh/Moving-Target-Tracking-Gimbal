"""Run single-process, matched Monte Carlo trials. All errors include FOV losses."""
import csv
from pathlib import Path
import numpy as np
from plant.closed import ROOT, metrics, simulate, settings, build


def score(cfg, log):
    full = metrics(cfg, log)
    return {**metrics(cfg, log, cfg['study']['acquisition_s']),
            **{'full_'+k:v for k,v in full.items()}}


def study(cfg, count, paired, folder, search=False):
    folder.mkdir(parents=True, exist_ok=True)
    first = cfg['study']['first_seed']
    with (folder/('search.csv' if search else 'trials.csv')).open('w', newline='') as f:
        for j in range(count):
            seed = first+j
            modes = (('aligned','camera','late') if j<paired else ('aligned',))
            for mode in (('search',) if search else modes):
                d = simulate(cfg, 'trial', mode, seed, cfg['study']['duration_s'])
                row = dict(seed=seed, mode=mode, **score(cfg, d))
                if not j and mode in ('aligned','search'):
                    out = csv.DictWriter(f, list(row))
                    out.writeheader()
                out.writerow(row)
            f.flush()
            if (j+1)%25==0:
                print('completed',j+1,'of',count,flush=True)


if __name__ == '__main__':
    build()
    c = settings()
    study(c, c['study']['trials'], c['study']['paired'], ROOT/'docs'/'validation')

