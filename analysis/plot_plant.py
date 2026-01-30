"""Step 1 figures: open-loop checks of the gimbal model, and the base and target motions.
Run from the project folder:  python analysis/plot_plant.py"""

import copy
import os
import sys
from math import degrees

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from analysis.style import AQUA, BLUE, MUTED, ORANGE, YELLOW, plt, save  # noqa: E402
from plant import config, open_loop  # noqa: E402
from plant.motion import TargetMotion  # noqa: E402
from plant.rotations import az_el  # noqa: E402

cfg = config.load()

# ---- open-loop checks --------------------------------------------------------------------
fig, ax = plt.subplots(2, 2, figsize=(9, 5.6))

turn = open_loop.run(cfg, "turn", 20.0)
a = ax[0, 0]
a.plot(turn["t"], turn["base_yaw"], color=MUTED, label="base yaw")
a.plot(turn["t"], turn["base_yaw"] + turn["pan"], color=BLUE, ls="--", label="camera heading")
a.set(title="No torque: the camera turns with the base", ylabel="angle (deg)")
a.legend()
a = ax[1, 0]
a.plot(turn["t"], turn["pan"], color=BLUE)
a.set(title="Joint slip over the same run (friction holds it)", xlabel="time (s)", ylabel="slip (deg)")

tau = 5.0e-3
no_cog = copy.deepcopy(cfg["gimbal"])
no_cog["pan"]["cogging_amp"] = 0.0
step = open_loop.run(cfg, "still", 2.0, tau_pan=tau, gimbal_cfg=no_cog, log_every=2)
step_cog = open_loop.run(cfg, "still", 2.0, tau_pan=tau, log_every=2)
rate, angle, w_end, T = open_loop.step_response_by_hand(cfg["gimbal"]["pan"], tau, step["t"])
a = ax[0, 1]
a.plot(step["t"], rate, color=MUTED, lw=4, alpha=0.5, label="hand calculation")
a.plot(step["t"], step["pan_rate"], color=ORANGE, ls="--", label="simulation")
a.plot(step_cog["t"], step_cog["pan_rate"], color=AQUA, lw=1, label="simulation, cogging on")
a.axhline(w_end, color=MUTED, lw=0.8, ls=":")
a.set(title=f"Constant {tau * 1e3:.0f} mN m on the pan motor (time constant {T:.1f} s)", ylabel="joint rate (rad/s)")
a.legend(loc="lower right")
a = ax[1, 1]
a.plot(step["t"], step["pan"] - np.degrees(angle), color=ORANGE)
a.set(title="Simulated minus hand-calculated angle", xlabel="time (s)", ylabel="gap (deg)")

fig.tight_layout()
save(fig, "step1_open_loop.png")

# ---- base and target motion ----------------------------------------------------------------
fig, ax = plt.subplots(1, 3, figsize=(11, 3.2))
shake = open_loop.run(cfg, "shake", 5.0, log_every=2)
a = ax[0]
for k, c in (("base_roll", BLUE), ("base_pitch", ORANGE), ("base_yaw", AQUA)):
    a.plot(shake["t"], shake[k], color=c, lw=1.2, label=k.split("_")[1])
a.set(title="Base shake (first 5 s)", xlabel="time (s)", ylabel="angle (deg)")
a.legend(ncol=3, loc="upper right")

t = np.linspace(0.0, cfg["sim"]["duration"], 801)
for name, c in (("line", BLUE), ("circle", ORANGE), ("weave", YELLOW)):
    tgt = TargetMotion(cfg["target"][name])
    az, el = np.array([az_el(tgt.position(s)) for s in t]).T
    ax[1].plot(t, np.degrees(az), color=c, label=name)
    ax[2].plot(np.degrees(az), np.degrees(el), color=c, label=name)
    ax[2].plot(degrees(az[0]), degrees(el[0]), "o", color=c, ms=4)
ax[1].set(title="Target bearing from the gimbal", xlabel="time (s)", ylabel="azimuth (deg)")
ax[1].legend()
ax[2].set(title="Target path in the sky (dot = start)", xlabel="azimuth (deg)", ylabel="elevation (deg)")

fig.tight_layout()
save(fig, "step1_motion.png")
