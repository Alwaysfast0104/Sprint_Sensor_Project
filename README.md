# Sprint Sensor Project

How much can a moving average smooth a noisy distance signal before it starts to hide the peak height of a sprinter's heel?

This C++ project explores that question alongside a second one. Can piecewise linear calibration correct a sensor's distance-dependent bias without distorting the shape of each stride?

**Phase 2** · The reference trajectory generator and its tests are implemented. Sensor noise, filtering, calibration and evaluation are planned.

## Background

The original prototype used an Arduino and a shoe-mounted ultrasonic sensor to measure the distance from the sensor to the ground during a sprint. The original Python code and recordings are unavailable. This C++ reimplementation uses reproducible synthetic signals so that each estimate can be compared with a known reference.

The model treats the heel as the sensor location and defines ground contact as zero clearance. It makes no inference about thigh position or running efficiency.

## Reference trajectory

One stride starts at touchdown and ends when the **same foot** touches down again.
For a stride period $T = 1/f$, contact time $c$ and local time $u = t \bmod T$,
the heel stays at zero until lift-off. During swing its height is

$$
h(t) = H \sin^2\left(\pi \frac{u-c}{T-c}\right), \qquad c < u < T.
$$

Setting $c = 0$ gives a full-period sine-squared curve. The model assumes constant
stride frequency, identical strides and symmetric ascent and descent. All example
values are synthetic and can be changed in [src/main.cpp](src/main.cpp).

| Demo parameter | Value | Meaning |
| --- | ---: | --- |
| `strideFrequency` | 2 Hz | One same-foot stride every 0.50 s |
| `maxHeight` | 0.40 m | Continuous peak height |
| `samplingRate` | 100 Hz | One sample every 0.01 s |
| `contactTime` | 0.10 s | Time at zero height at the start of each stride |
| `duration` | 1.00 s | Two strides |

`trueDistance(t)` evaluates the continuous curve in metres. `generateSignal(duration)`
returns heights at times `i / samplingRate` strictly before the end of the interval.
The demo prints 100 samples from 0.00 to 0.99 s, with peaks at 0.30 and 0.80 s.
At other sampling rates, the continuous peak can fall between samples.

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

From the repository root in PowerShell with MinGW g++ (C++17), run

```powershell
g++ -std=c++17 -Wall -Wextra -Iinclude src/SprintSimulator.cpp src/main.cpp -o sprint_demo.exe
.\sprint_demo.exe
g++ -std=c++17 -Wall -Wextra -Iinclude src/SprintSimulator.cpp tests/test_simulator.cpp -o test_simulator.exe
.\test_simulator.exe
```

With CMake 3.16 or newer and a single-configuration generator, use

```sh
cmake -S . -B build
cmake --build build
cd build
ctest --output-on-failure
./sprint_demo
```
