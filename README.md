# Where was the camera 40 milliseconds ago?

A camera on a shaking base has to keep a moving orange marker centered. By the time an image arrives, the camera has turned. **Which way was it pointing when the shutter opened?**

[Watch the 20-second replay](out/gimbal.mp4) · [Open the interactive player on Windows](Replay.cmd) · [Reproduce the study](docs/study.md) · [See the feedback loop](out/figures/architecture.png)

![Time-aligned tracking with joint motion, reconstructed camera view and all three visual controllers](out/figures/replay.png)

The Python simulation renders a bright marker, measures it with OpenCV and feeds the delayed centroid and a simulated mount IMU to a C++ controller. The controller keeps 128 attitude samples. It rotates each sighting using the **capture pose**, estimates marker motion, then predicts where to look now. The landscape above illustrates the geometry. [These grayscale images](out/figures/centroid.png) show what the detector sees.

## Does it hold 0.5°?

On one 20 s weave with a turning, vibrating base, the aligned controller started 19° off center and spent **267 ms above 0.5°**. Including acquisition, RMS error was **1.328°**. The table scores every millisecond from 1 to 20 s using the same motion, noise draws and drop schedule.

| Controller | RMS | 95th percentile | Outside image |
|---|---:|---:|---:|
| Camera only, with joint speed feedback | 1.203° | 1.932° | 0 s |
| Fusion using arrival pose | 3.389° | 5.630° | 0 s |
| Fusion using capture pose | **0.059°** | **0.100°** | **0 s** |
| Gyro hold, no visual tracking | 24.641° | 40.313° | 5.905 s |

The two fusion controllers give identical results at zero delay. At 40 ms the same gains drive the uncompensated loop into oscillation. [Compare delays, acquisition and a camera outage](out/figures/tracking.png).

## What if the marker starts outside the image?

Waiting for a detection left the camera looking in the wrong direction. A startup sweep raised the count below 0.5° RMS from **331 to 498 of 500** four-second trials when scored from 1 s onward. **Only 16 of 500** met the goal including startup, with either approach. [Two trials expose the cost of searching left first](out/figures/failures.png). A separate 100-seed check and the complete scores are in the [study](docs/study.md).

## Try it

The supplied MP4 plays independently. For interactive replay use Python with the packages below. A fresh build also needs C++17 g++ on PATH. The tested host used Python 3.13 and MinGW GCC 13.2. FFmpeg is only needed to regenerate the video.

```sh
python -m pip install -r requirements.txt
python run_all.py --play
```

With existing logs, run `python -m analysis.player` or double-click **Replay.cmd**. Switch at the same instant with **1** aligned, **2** camera, **3** arrival pose or **4** gyro hold. **Space** pauses, **A/D** step 20 ms, dragging on the plot seeks, **R** restarts and **Q** quits.

This is a software experiment. The same C++ loop ran on the host and an emulated STM32F405 for 20,000 paired ticks. [The functional check](docs/arm.json) says nothing about meeting deadlines on physical hardware.
