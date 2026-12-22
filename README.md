# Moving-Target Tracking Gimbal

A camera on a shaking base has to keep a moving marker centered. At 10°/s, a 40 ms delay lets the camera turn **0.4°** before a frame arrives. That alone nearly consumes the 0.5° pointing budget. This simulation tests whether a controller can separate camera motion from marker motion.

[Replay video](out/gimbal.mp4) · [Study details](docs/study.md) · [Feedback loop](out/figures/architecture.png)

![Gimbal attitude, simulated grayscale exposure, centroid offsets and pointing errors for four controllers](out/figures/replay.png)

## How it works

The Python simulation renders a bright marker, measures it with OpenCV and feeds the delayed centroid and a simulated mount IMU to a C++ controller. The controller keeps 128 attitude samples. It rotates each sighting using the **capture pose**, estimates marker motion, then predicts where to look now.

The same C++ loop ran on the host and an emulated STM32F405 for 20,000 paired ticks with [matching outputs](docs/arm.json).

## Pointing accuracy

All four controllers ran the same 20 s weave on a turning, vibrating base, with the same noise and dropped frames. The table scores 1 to 20 s.

| Controller | RMS | 95th percentile | Outside image |
|---|---:|---:|---:|
| Camera only, with joint speed feedback | 1.203° | 1.932° | 0 s |
| Fusion using arrival pose | 3.389° | 5.630° | 0 s |
| Fusion using capture pose | **0.059°** | **0.100°** | **0 s** |
| Gyro hold, no visual tracking | 24.641° | 40.313° | 5.905 s |

The capture-pose controller started 19° off center and spent **267 ms above 0.5°**. Including that startup, its RMS error was 1.328°. With no delay, the two fusion controllers give identical results. [Delay sweep, acquisition and camera outage](out/figures/tracking.png)

## Startup search

If the marker starts outside the image, the camera sweeps to find it. The sweep raised the number of four-second trials below 0.5° RMS from **331 to 498 of 500**, scored from 1 s onward. Counting startup, 16 of 500 met the goal with or without the sweep. [The two failures](out/figures/failures.png)

## Running it

Install Python and put C++17 g++ on PATH.

```sh
python -m pip install -r requirements.txt
python -m analysis.player
```

On Windows you can also double-click **Replay.cmd**. Press **Space** to pause and **1** to **4** to switch controllers. `python run_all.py --play` repeats the simulation before playback.
