"""Step 1 checks: the plant's open-loop responses match hand calculations.
Run from the project folder:  python tests/test_plant.py"""

import copy
import os
import sys
from math import radians

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from plant import config, open_loop  # noqa: E402
from plant.gimbal import Gimbal, pointing_error  # noqa: E402
from plant.motion import BaseMotion  # noqa: E402

fails = 0


def check(name, ok, detail):
    global fails
    print(("PASS  " if ok else "FAIL  ") + name + ": " + detail)
    if not ok:
        fails += 1


cfg = config.load()

# 1. No torque, base turning slowly: friction should carry the camera round with the base.
#    Holding the camera needs J * (base angular accel) = 5e-4 * 0.052 = 2.6e-5 N m, far below
#    the 2e-3 N m of dry friction, so the joint should barely slip.
log = open_loop.run(cfg, "turn", 20.0)
slip = np.max(np.abs(log["pan"]))
turned = np.max(np.abs(log["base_yaw"]))
check("no torque, camera turns with the base", slip < 0.1,
      f"base turned {turned:.1f} deg, joint slipped at most {slip:.4f} deg (limit 0.1)")

# 2. Constant torque, base still, cogging off: compare with the hand solution.
g_cfg = copy.deepcopy(cfg["gimbal"])
g_cfg["pan"]["cogging_amp"] = 0.0
tau = 5.0e-3
log = open_loop.run(cfg, "still", 2.0, tau_pan=tau, gimbal_cfg=g_cfg)
rate, angle, w_end, T = open_loop.step_response_by_hand(cfg["gimbal"]["pan"], tau, log["t"])
rate_err = abs(log["pan_rate"][-1] - rate[-1]) / w_end
angle_err = np.max(np.abs(radians(1) * log["pan"] - angle)) / abs(angle[-1])
check("constant torque, final rate", rate_err < 0.01,
      f"sim {log['pan_rate'][-1]:.4f} rad/s, hand {rate[-1]:.4f} rad/s "
      f"(end rate {w_end:.2f} rad/s, time constant {T:.2f} s), off by {100 * rate_err:.2f}%")
check("constant torque, angle history", angle_err < 0.01,
      f"worst angle gap {100 * angle_err:.2f}% of the final {np.degrees(angle[-1]):.1f} deg")

# 3. Geometry: base yawed 10 deg right, pan 10 deg left, tilt 5 deg up. The boresight then
#    points due north, 5 deg up, so a target there has zero pointing error.
g = Gimbal(cfg["gimbal"], BaseMotion({"yaw": {"offset_deg": 10.0}}), pan=radians(-10), tilt=radians(5))
target = (100.0 * np.cos(radians(5)), 0.0, -100.0 * np.sin(radians(5)))
err = max(abs(e) for e in pointing_error(g.camera_attitude(), target))
check("pointing geometry", err < 1e-9, f"error {err:.1e} rad for a target on the boresight")
# and a target 2 deg to the right of the boresight (in camera axes) shows +2 deg pan error, 0 tilt
from plant.rotations import apply  # noqa: E402
target = apply(g.camera_attitude(), (np.cos(radians(2)), np.sin(radians(2)), 0.0))
_, e_pan, e_tilt = pointing_error(g.camera_attitude(), target)
check("pointing error sign", abs(np.degrees(e_pan) - 2.0) < 1e-9 and abs(np.degrees(e_tilt)) < 1e-9,
      f"pan error {np.degrees(e_pan):.3f} deg, tilt error {np.degrees(e_tilt):.3f} deg (want +2, 0)")

print(f"{fails} failed")
sys.exit(1 if fails else 0)
