"""Clock the STM32 QEMU guest through USART1. Compare each response to host C++."""
import argparse
import json

import subprocess
import sys

from contextlib import contextmanager
import numpy as np
from plant.closed import ROOT, Output, settings, simulate, metrics, Host, build

PREFIX = ['wsl', '-d', 'Ubuntu-24.04','--'] if sys.platform=='win32' else []


@contextmanager
def guest():
    command = PREFIX + ['qemu-system-arm','-M','olimex-stm32-h405','-display','none',
                        '-monitor','none','-kernel','build/tracker.elf','-serial','stdio']
    proc = subprocess.Popen(command, stdin=subprocess.PIPE, stdout=subprocess.PIPE)
    from threading import Timer
    watchdog = Timer(75, proc.kill)
    watchdog.start()
    try:
        if proc.stdout.read(1)!=b'G':
            raise RuntimeError('missing boot signature')
        def exchange(packet):
            proc.stdin.write(bytes(packet))
            proc.stdin.flush()
            return Output.from_buffer_copy(proc.stdout.read(32))
        yield exchange
    finally:
        watchdog.cancel()
        proc.stdin.close()
        proc.terminate()
        proc.wait(timeout=10)


def compare(case, duration):
    cfg = settings()
    mode, seed = ('search',1293) if case=='trial' else ('aligned',7)
    host = Host()
    errors = np.zeros(7)
    with guest() as mcu:
        def driver(packet):
            a, b = host(packet), mcu(packet)
            if a.last!=b.last:
                raise ValueError('frame mismatch')
            diff = np.abs(np.frombuffer(bytes(a),'<f4',7)-np.frombuffer(bytes(b),'<f4',7))
            np.maximum(errors, diff, out=errors)
            return b
        log = simulate(cfg, case, mode, seed, duration=duration, driver=driver)
    if not np.all(errors<1e-5):
        raise AssertionError(errors)
    return dict(case=case, mode=mode, seed=seed, ticks=len(log['t']), max_abs_delta=errors.tolist(),
                **metrics(cfg, log))


if __name__=='__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--seconds', type=float, default=4.)
    args = parser.parse_args()
    build()
    rows = []
    for case in ('step','hold','track','outage','trial'):
        rows.append(compare(case,args.seconds))
        print(rows[-1],flush=True)
    (ROOT/'out'/'arm.json').write_text(json.dumps(rows,indent=2))


