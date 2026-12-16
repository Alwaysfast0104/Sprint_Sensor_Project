# Sprint Sensor Project

How much can a moving average smooth a noisy distance signal before it starts to hide the peak height of a sprinter's heel?

This C++ project explores that question alongside a second one. Can piecewise linear calibration correct a sensor's distance-dependent bias without distorting the shape of each stride?

**Status** · Project structure only. The simulator, algorithms and tests are planned. No experimental results are available yet.

## Background

The original prototype used an Arduino and a shoe-mounted ultrasonic sensor to measure the distance from the sensor to the ground during a sprint. The original Python code and recordings are unavailable. This C++ reimplementation will use reproducible synthetic signals so that each estimate can be compared with a known reference.

The simulated distance represents sensor-to-ground clearance. It does not directly measure thigh position or running efficiency.

## Planned workflow

| Stage | Purpose |
| --- | --- |
| 1. Reference trajectory | Generate a time series of heel clearance with known peak heights and times. |
| 2. Sensor simulation | Add distance-dependent bias and random noise with a recorded seed. |
| 3. Moving average | Smooth the readings using a trailing window of configurable length. |
| 4. Calibration | Interpolate between measured and reference distances using separate calibration samples. |
| 5. Evaluation | Compare raw, filtered, calibrated and combined estimates on the same held-out trajectories. |

## Evaluation plan

Report mean absolute error and root mean square error in millimetres. For each window length, also compare peak height error in millimetres and peak timing error in milliseconds. A lower average error can still come at the cost of a delayed or flattened peak.

## Repository layout

| Directory | Contents |
| --- | --- |
| [include/](include/) | C++ headers |
| [src/](src/) | C++ implementations |
| [tests/](tests/) | Unit and integration tests |
| [data/](data/) | Synthetic signals and calibration samples |
| [scripts/](scripts/) | Plotting and analysis scripts |
| [results/](results/) | Evaluation tables and figures |
| [docs/](docs/) | Model assumptions and design notes |

## Getting started

With CMake 3.16 or newer and a C++17 compiler, run the following from the repository root.

```sh
cmake -S . -B build
```

This step configures the project and checks compiler detection. There is no executable or test target yet. The first implementation milestone is the reference trajectory generator.
