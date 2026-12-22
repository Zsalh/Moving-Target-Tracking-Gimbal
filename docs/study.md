# Reproducing the pointing study

The question is whether aligning a delayed sighting with the correct attitude makes the marker easier to track. A second experiment asks how often the camera finds the marker in the first place. All performance figures here come from simulations.

## Run the experiments

From the project root, install [the Python dependencies](../requirements.txt) and put C++17 g++ on PATH. The Windows build used Python 3.13.5, NumPy 2.3.4, OpenCV 5.0.0, PyYAML 6.0.2, Matplotlib 3.10.6, Pillow 12.3.0 and GCC 13.2. Plotting uses a noninteractive backend. Interactive replay requires OpenCV with a display backend.

| Command | Scope |
|---|---|
| `python run_all.py --test` | Build the host library and run the tests |
| `python run_all.py` | Add the nominal runs, failure replays, delay sweep, sensor characterization, NPZ logs, scores and figures |
| `python run_all.py --video` | Include the H.264 replay with FFmpeg on PATH |
| `python run_all.py --study` | Include both randomized studies in one process |
| `python run_all.py --all` | Run all host work, including video and both studies |
| `python -m analysis.player` | Play the saved 20 s run. The display library builds on first use |
| `python analysis/plot_plant.py` | Regenerate the two open-loop figures |

The long runs use one worker. Repeats write under `out/`. Reference CSV and JSON files live here in `docs/`. [Plant settings](../config.yaml) and [experiment settings](../experiment.yaml) are separate. Controller constants are compiled into [control.hpp](../firmware/control.hpp). Keep the 1 ms clock, torque limit and nominal inertia consistent when changing the design. See the [plant tests](../tests/test_plant.py), [open-loop checks](../out/figures/step1_open_loop.png) and [motion profiles](../out/figures/step1_motion.png).

## What the controller knows

![Signal path, update rates, latency and scoring](../out/figures/architecture.png)

**Frames.** World coordinates are north, east and down. Camera x points forward, y right, z down. The camera-to-world rotation is the base rotation times a pan about local z and a tilt about the new y. Positive tilt looks up. The mount gyro senses the angular velocity of this composite rotation in camera coordinates. A regression test differentiates the rotation independently and compares the skew entries of Rᵀ dR/dt with all three gyro rates. Substituting base rates misses the joint motion.

**Plant.** Each balanced axis integrates inertial rate from motor torque minus viscous friction, smoothed dry friction and sinusoidal cogging. Joint speed subtracts the moving support's projected rate. A torque command is held for two 0.5 ms RK4 steps. [The plant](../plant/gimbal.py) omits axis coupling torques. The feedback runs tabulate the same analytic support rates at half-step spacing. Tests compare the table with the analytic functions and repeat a run with half the integration step. There is no roll actuator, mechanical stop, cable wrap, backlash, motor current loop or structural flexibility.

**IMU.** The pivot is fixed in translation. In units of g the expected accelerometer output is world up expressed in camera axes. A lever arm or linear acceleration would corrupt this approximation. The one-sided noise densities of 2.8 mdps/√Hz and 70 µg/√Hz use [TDK's ICM-42688-P product data](https://www.invensense.tdk.com/en-us/products/6-axis/icm-42688-p). The idealized white noise standard deviation is density times √500 at 1 kHz. Per-axis Gaussian offsets of 0.08°/s and 2 mg and Brownian increments scaled by √dt are assumptions. No device was characterized in the lab.

A 600 s stationary simulation of gyro z gave **2.802 mdps/√Hz** from the median of Allan deviation times √(2τ) below 30 ms. The overlapping estimator takes the RMS difference of adjacent length-m means shifted one sample at a time, divided by √2. The white component falls as 1/√τ. A rate random walk with intensity q contributes q√(τ/3). This checks the injected model. Constant offset cancels, and long averaging times have fewer independent samples. [Plot](../out/figures/allan.png) · [Samples of the curve](allan.csv)

**Vision.** A 640 × 480 pinhole camera has 60° horizontal coverage and square pixels. Every 20 ms the simulator draws a bright spot with a short line spread based on the previous displacement and a nominal 2 ms exposure. The background is a fixed noise field. Independent 0.18 px jitter perturbs the marker. A threshold and intensity moments recover the centroid. The test averaged **0.227 px** radial error across 180 interior examples. The image has no competing bright objects, lens distortion, rolling shutter or variable lighting. The marker has fixed apparent size. Frames drop independently with probability 0.03 and otherwise take 40 ms to arrive. The motion blur model is approximate, particularly across jumps.

![Three simulated grayscale images with measured centroid circled and the image center marked](../out/figures/centroid.png)

Orange circles show measured centroids. Green crosses mark the image center. The evidence script reconstructs these exposures and checks the delivered offsets against the log. The replay reconstructs each 640 × 480 exposure with the seed 7 camera model, using both the current and previous projected positions for motion blur. The cross shows the image center. The brackets follow the detected centroid. The inset enlarges the central field, with the inner ring at 0.5° and an amber point on the outer edge for values beyond the display range. Pixel offsets are positive right and down. An exposure can contain a visible marker even if its packet is dropped. Fix age comes from the last measurement used by the controller. The camera panel shows the current exposure, while the true LOS error comes from geometry.

The [display model](../analysis/optics.cpp) draws the base, cradle and camera with their logged rotations. Housing dimensions, finishes and lighting are illustrative. This library has no connection to the firmware. The player uses the supplied 20 s recording, with state at 20 ms intervals. The results table uses the 1 kHz scores in `out/scores.csv` for fresh runs or [the reference scores](scores.csv) for the bundled recording. After building with `python run_all.py --test`, run `python -m unittest discover -s tests -p replay_tests.py -v` to compare the reference replay with four fresh simulations and exercise the controls.

The graph samples at 50 Hz and floors its display at 0.01°. The MP4 uses 25 fps. Scoring uses 1,000 samples per second.

**Estimation.** A normalized quaternion advances using trapezoidal body rates and a 0.65 s⁻¹ gravity correction. Gravity fixes two orientation degrees of freedom. Absolute yaw is unobservable because a rotation about vertical leaves gravity unchanged and the moving marker has no known world bearing onboard. The estimator uses a local heading convention. A deliberate 0.01 rad/s yaw bias accumulates 0.05 rad in five seconds in the regression test. A common heading offset cancels when the captured ray is expressed back in the current camera frame. Bias drift during the interval still matters.

A 128-entry ring buffer holds camera poses. The controller rejects future, duplicate, out-of-order and expired detections. A unit ray from the centroid is rotated into the local reference frame. An alpha-beta filter uses gains 0.78 and 0.29 to correct direction and tangent velocity. The velocity is projected onto the tangent plane. A gap longer than 150 ms or chord residual over 0.04 resets the estimate. Propagation to the control epoch supplies pointing error and rate feedforward. No world target position, base attitude or true pointing error enters this estimator.

**Control.** Every 10 ms the outer loop requests camera z and y rates from right and negative down error with gain 21 s⁻¹ plus predicted angular motion, limited to ±1.8 rad/s. At 1 kHz each PI loop uses nominal inertia J with gains 340J and 15000J. The integral freezes during saturation unless the error would unwind it. Both torque limits are ±0.08 N m. Using camera z as the pan channel approximates the motor projection at modest tilt. High elevation and large roll would need explicit kinematic allocation. After a sighting exceeds 150 ms of age, the next outer update requests zero rates.

## Matched comparisons

Seed 7 starts at rest relative to the moving base, with zero joint angles. The 20 s reference uses the shake-and-turn profile and weaving marker. Mode comparisons reuse the same length, motion and independently seeded IMU, jitter and drop draws. Each camera renders its own view. Changing duration changes the layout of random draws, so four- and five-second runs are separate realizations. The camera-only baseline has an ideal joint-speed servo, gain 12 s⁻¹ on delayed image error and no inertial stabilization. The gyro-only control requests zero inertial rates. Both fusion modes share gains. The arrival-pose mode associates a detection with current attitude and extrapolates only since arrival. The aligned mode uses capture attitude and the entire age.

![Acquisition, tracking, delay variation and blackout response](../out/figures/tracking.png)

The [delay sweep](delay.csv) holds all other parameters fixed on five-second runs. From 1 to 5 s both estimates give 0.0388° RMS at zero latency. At 20 ms the two RMS values are 0.0686° and 0.0459°. At 40 ms they separate to 3.386° and 0.0562°. In the 20 s example, the uncompensated predictor feeds camera motion back as apparent marker motion and saturates for 1.205 s after the first second. This comparison probes timing sensitivity with fixed gains. A separately tuned, slower baseline may perform better.

**Scoring.** For true camera-frame direction (x, y, z), LOS error is atan2(√(y² + z²), x) in degrees. RMS is the square root of the mean squared total angle. P95 is the sample percentile within one run. Scores include every tick, even during losses. The primary tracking window begins at 1 s regardless of acquisition. Fields prefixed `full_` start at zero. Stop times are exclusive. `outside_s` counts time the marker center is behind the camera or outside the image. `stale_s` counts time without a used sighting or with capture age above 150 ms. They can overlap. IMU-only ignores every sighting. `above_s` counts error above 0.5°. A trial passes the RMS test only below 0.5°.

| Five-second check | Simulated outcome |
|---|---|
| Stationary marker with base motion | 0.037° RMS and 0.069° P95 from 1 s |
| 5° azimuth step at 1 s on a still base | 96 ms rise from 10 to 90%, 147 ms to 90%, 0.82% overshoot |
| Suppressed captures from 2 to 2.6 s | 0 s outside, 0.509 s stale and 0.606° P95 from 1 s |
| Forced direction change outside image from 2 to 3 s | 1.000 s outside, 0.909 s stale and 47.48° RMS from 1 s |

[Full scenario scores](scores.csv) · [Step and host diagnostics](details.json) · [Test implementations](../tests/closed_tests.py)

## Acquisition and repeatability

Each trial lasts four seconds. For seeds 1001–1500, independently scale each base sinusoid amplitude by a uniform factor in [0.65, 1.5] and randomize phase over a full turn. Scale marker drift speed by [0.5, 1.7], weave amplitudes by [0.6, 1.5] and frequencies by [0.75, 1.4], with new phases. Keep the mechanical parameters fixed. The first 100 also run both visual baselines. The original 500 runs revealed a startup weakness, so this set informed the sweep design. The [100 fresh seeds](check/summary.csv) from 2001–2100 exercise all four visual variants after the design change. The complete study has 1,600 controller runs, 600 distinct scenarios.

The optional sweep begins at 100 ms if no sighting has arrived. It turns left at 1.6 rad/s for 650 ms, right for 1.3 s and left for 650 ms, repeating until a detection. Left first reflects the nominal initial geometry. After a valid detection it uses normal aligned fusion. There is no general search after subsequent lock loss.

| Four-second sample | RMS below 0.5° from 1 s | Median RMS | Median within-run P95 | Total outside from 1 s | RMS below 0.5° from startup |
|---|---:|---:|---:|---:|---:|
| Original aligned | 331/500 | 0.083° | 0.135° | 349.628 s | 16/500 |
| With sweep | 498/500 | 0.071° | 0.116° | 0.849 s | 16/500 |
| Fresh camera only | 0/100 | 1.376° | 2.122° | 52.265 s | 0/100 |
| Fresh arrival pose | 0/100 | 3.450° | 5.747° | 55.227 s | 0/100 |
| Fresh aligned | 72/100 | 0.071° | 0.117° | 55.227 s | 0/100 |
| Fresh with sweep | 100/100 | 0.069° | 0.112° | 0 s | 0/100 |

![Empirical distribution of trial RMS with and without the first second](../out/figures/acquisition.png)

The sweep converted 168 failures into passes and one pass into a failure. Across the 500 sweep runs, the 95th percentile **across trial RMS values** was 0.106°. The worst RMS was 22.10°. Total time outside from startup was 49.947 s of 2,000 s. The study supports a conditional tracking result. It does not establish continuous sub-half-degree pointing or performance under unmodeled disturbances.

![Two cases that started just beyond the right image edge](../out/figures/failures.png)

Both failures started just beyond +30° and swept away from the marker. Seed 1127 would have acquired at 0.52 s by waiting. Searching delayed the first message until 1.42 s. Seed 1293 never acquired by waiting. With search it received a first message at 1.52 s and ended at 0.070° error. Both failures remain in all statistics.

[Original runs](validation/trials.csv) · [Sweep pairs](validation/search.csv) · [Original summary](validation/summary.csv) · [Fresh baselines](check/trials.csv) · [Fresh sweep](check/search.csv) · [Fresh summary](check/summary.csv)

## Host and emulated firmware

The host shared library and bare-metal ARM image both include [the fixed-storage C++ controller](../firmware/control.hpp). The host wrapper is single-instance. Each simulation starts with tick zero. Clocks and camera timestamps are synchronized by construction. The host timer brackets the Python-to-C++ call including dispatch and excludes image processing and dynamics. The saved reference measured 1.2 µs median, 1.5 µs P95 and 97.4 µs maximum across the 20,000 aligned calls on this Windows host. These are observations on one run and will vary.

The independent ARM check uses [QEMU's Olimex STM32 H405 model](https://www.qemu.org/docs/master/system/arm/stm32.html) with Cortex-M4F, QEMU 8.2.2 and Arm GNU 13.2.1 under Ubuntu 24.04. To repeat, provide `arm-none-eabi-g++`, Arm binutils and `qemu-system-arm` on the Linux PATH. On Windows run from PowerShell with the Ubuntu-24.04 WSL distribution.

```sh
wsl -d Ubuntu-24.04 -- sh emulation/build.sh
python -m emulation.check
```

On Linux run `sh emulation/build.sh` followed by the same Python command. Python builds a fresh host library. The guest resets between cases. Each tick sends a 52-byte little-endian input packet via emulated USART1 and receives a 32-byte response. The guest drives the Python plant. The host processes the same packets as a shadow controller. The harness checks the last accepted capture and the maximum absolute differences of two torques, two rate commands and three boresight components with a 1e-5 threshold.

All seven differences were zero for all **20,000 ticks** across step, hold, tracking, outage and sweep seed 1293, four seconds each. [ARM results](arm.json) include full-run LOS scores. The linked image reported 2,864 bytes of text, 2,136 bytes of BSS and zero initialized data, excluding runtime stack use.

The test uses polling and lockstep transactions. Virtual time, clock configuration, baud generation, sensor drivers, interrupt scheduling, deadline jitter and worst-case execution time were outside the check. At 8N1 the serialized 84 bytes alone would require 840,000 bit/s for 1,000 request-response pairs per second before allowing for execution or additional framing. A real design would need a transport budget, driver validation and on-board timing measurements. No physical board or measured sensor data were used.
