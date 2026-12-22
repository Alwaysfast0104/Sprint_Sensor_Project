# Sprint Sensor Project

How much can a moving average smooth a noisy distance signal before it starts to hide the peak height of a sprinter's heel?

This C++ project explores that question alongside a second one. Can piecewise linear calibration correct a sensor's distance-dependent bias without distorting the shape of each stride?

**Phase 6** · Save and replay a simulated trial as two CSV files. The [calibration table](data/calibration.csv) contains nine static distances. The [recording](data/simulated_sensor_data.csv) pairs 100 reference heights with raw, filtered, calibrated and combined estimates over two strides.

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

## Sensor simulation

[SensorModel](include/SensorModel.hpp) maps each true distance $x$ to a raw
reading $y$ in metres. For a received echo the model is

$$
y = ax^2 + bx + c + \epsilon + o, \qquad \epsilon \sim \mathcal{N}(0,\sigma^2).
$$

The demo uses the following synthetic assumptions. They have not been fitted to
hardware measurements. Edit `SensorConfig` in [src/main.cpp](src/main.cpp) to
change the experiment and rebuild.

| Field | Demo value | Meaning |
| --- | ---: | --- |
| `quadratic` | 0.10 m⁻¹ | Distance-dependent curvature $a$ |
| `gain` | 1.0 | Linear gain $b$ |
| `offset` | 0.002 m | Constant offset $c$ |
| `noiseStdDev` | 0.005 m | Gaussian noise standard deviation $\sigma$ |
| `outlierProbability` | 0.01 | Chance of a spike on a received echo |
| `outlierMagnitude` | 0.050 m | Spike $o$ is equally likely to be positive or negative, otherwise zero |
| `missingProbability` | 0.01 | Chance of losing the echo at each timestamp |
| `seed` | 42 | Initial seed for the random number generator |

At 0.40 m the noiseless response is 0.418 m. Of the 18 mm error, 16 mm
comes from curvature and 2 mm from the offset. Near ground contact, the raw
reading can be negative. Clipping it to zero would bias the average upwards.

`measure(x)` returns one reading. `measureSignal(signal)` keeps one entry per
input sample, including missing echoes. An empty `rawDistance` prints as
`--` and is distinct from a valid zero. The `isOutlier` label records an
injected spike for evaluation only. The filter receives only the raw readings.
A 1% probability does not guarantee one event per 100 samples.

A fresh `SensorConfig{}` enables only Gaussian noise. Set `noiseStdDev` to zero
on that configuration for an ideal sensor. Each model advances its random
stream across calls. Recreate it with the same configuration and input to
replay a run on the same C++ standard library implementation. Distribution
algorithms can vary between implementations.

## Moving average

The demo uses a trailing window of **5 sampling instants**. Each call to
`update(rawDistance)` advances the window by one slot, including a missed echo.
The mean uses only the available readings in those slots, even during startup.
For example, with $N=3$, the input sequence `2, --, 4, 8` gives `2, 2, 3, 6`.
When every slot is empty the result is `--`. Zero, negative readings and spikes
all count. Call `reset()` between independent recordings.

Both [implementations](include/MovingAverageFilter.hpp) use $O(N)$ storage.
`NaiveMovingAverageFilter` sums the window on each update in $O(N)$ time.
`MovingAverageFilter` keeps a circular buffer, running sum and valid count.
It removes the oldest contribution and adds the incoming one in $O(1)$ time.

For a full window without gaps, the mean and nominal group delay are

$$
\bar{y}_t = \frac{1}{N}\sum_{i=0}^{N-1} y_{t-i},
\qquad \tau = \frac{N-1}{2 f_s}.
$$

At 100 Hz, a five-sample window adds 20 ms of delay. For independent noise
on a constant signal, it reduces a 5 mm standard deviation to about 2.24 mm
($5/\sqrt{5}$). A moving heel also changes height over the window.

### Peak height versus delay

The comparison uses the same first stride for every window. **Clean** filters
the reference alone to isolate smoothing. **Sensor** filters the simulated
readings, including bias and noise. **Delay** is theoretical. **Lag** measures
the time from the sampled reference peak to the filtered sensor peak, taking
the first maximum in a tie. Noise and missing echoes can change the observed lag.

| Window $N$ | Delay at 100 Hz | Clean peak | Loss from 400 mm |
| ---: | ---: | ---: | ---: |
| 1 | 0 ms | 400.0 mm | 0.0 mm |
| 3 | 10 ms | 398.4 mm | 1.6 mm |
| 5 | 20 ms | 395.1 mm | 4.9 mm |
| 7 | 30 ms | 390.3 mm | 9.7 mm |
| 9 | 40 ms | 383.9 mm | 16.1 mm |
| 11 | 50 ms | 376.2 mm | 23.8 mm |
| 15 | 70 ms | 357.0 mm | 43.0 mm |
| 21 | 100 ms | 321.0 mm | 79.0 mm |

These values use the default synthetic trajectory. A window that flattens
the peak can partly cancel a positive sensor bias. Peak height alone therefore
cannot establish which window works best over the full stride.

## Piecewise linear calibration

The demo holds a second simulated sensor at **0 to 40 cm in 5 cm steps**.
It uses the same sensor settings as the moving trial, with seed 43 for
calibration and seed 42 for the trial. At each distance it averages 100
received echoes. Misses trigger a retry, up to 1,000 attempts per point.
Spikes count because their simulation labels are unavailable to the algorithm.
The demo prints the resulting table. Use `--export` to save it with the recording.

Each [calibration point](include/PiecewiseLinearCalibrator.hpp) pairs a measured
mean $m_i$ with a known reference $r_i$, both in metres. For a new measurement
$m$ between two adjacent means, the corrected distance is

$$
f(m) = r_i + \frac{m - m_i}{m_{i+1} - m_i}(r_{i+1} - r_i).
$$

The calibrator sorts the pairs by measurement once. It requires at least two
finite pairs, distinct measured values and strictly increasing, non-negative
references. Each lookup uses `std::lower_bound` in $O(\log K)$ time for $K$
points. An exact match returns its reference. Outside the measured range,
the first or last segment is extended and the output carries a `*` flag.
This preserves negative estimates near contact and peaks above 40 cm.
Extrapolation is less certain because there is no reference on the far side.

| Demo column | Calculation | Missing echo |
| --- | --- | --- |
| Raw | Simulated reading | `--` |
| Filtered | Trailing mean of raw readings | Uses other echoes in the window, if any |
| Calib | Correct the raw reading | `--` |
| Combined | Correct the trailing mean | `--` only if the whole window is empty |

The correction is strictly increasing, so the filtered and combined peaks
occur at the same time. In one run with MinGW g++ 15.2 and $N=5$, the first
stride peaked at **408.0 mm** after filtering and **390.8 mm** after correction.
Both peaks lagged the 400 mm reference by 20 ms. The absolute peak error rose
from 8.0 to 9.2 mm in this stride. Calibration can correct sensor bias, but
it cannot recover peak height lost to averaging.

The [calibration tests](tests/test_calibration.cpp) isolate interpolation by
turning off noise, spikes and dropouts. At the eight midpoints between the
static distances, the nine-point curve has less than 0.063 mm absolute error
and beats a line through just the two endpoints. This bound applies only to
that noiseless simulation.

## Save and replay a trial

Run the executable from the repository root. Paths are relative to the current
working directory. The examples use a PowerShell build in that directory.

| Command | Behaviour |
| --- | --- |
| `.\sprint_demo.exe` | Simulate a new trial and compare eight filter windows. Leave files untouched. |
| `.\sprint_demo.exe --replay` | Read and validate both files in `data/`, then print the saved tables. |
| `.\sprint_demo.exe --export` | Create both files. Stop if either already exists. |
| `.\sprint_demo.exe --export --force` | Replace both files with a new simulation. Save a copy first to keep an earlier trial. |

Replay uses the stored timestamps and estimates. It does not run the random
sensor model or repeat the eight-window experiment. The files store the
results for one window. The example uses $N=5$ and the seeds listed above.

### CSV columns

`calibration.csv` pairs each known `reference_m` with the corresponding
100-echo mean `measured_m`. The correction maps measured values to references.

Each row in `simulated_sensor_data.csv` represents one sampling instant.

| Column | Meaning |
| --- | --- |
| `time_s`, `truth_m` | Elapsed seconds and true heel clearance in metres |
| `raw_m`, `filtered_m` | Sensor reading and trailing mean in metres |
| `calibrated_m`, `combined_m` | Correction of the raw reading and of the trailing mean in metres |
| `raw_status` | `received`, `outlier` or `missing` |
| `calibrated_extrapolated`, `combined_extrapolated` | 1 if the corresponding correction used an end segment outside the table, otherwise 0 |

An empty distance cell means no estimate was available. Zero and negative
values remain numeric. In the example at 0.03 s, a missed echo leaves
`raw_m` and `calibrated_m` empty. Earlier echoes still support a filtered
value of about 2.60 mm and a combined value of about −0.11 mm.

The [CSV reader](src/TrialCsv.cpp) expects the exact headers and unquoted
comma-separated fields with a decimal point. It accepts LF or CRLF and an
optional UTF-8 byte order mark. Export preserves double precision. Replay
checks increasing timestamps, echo status and both corrections against the
saved curve (absolute tolerance $10^{-12}$ m). Rounding the data in a
spreadsheet can break this check.

## Workflow

| Stage | Purpose |
| --- | --- |
| 1. Reference trajectory | Generate a time series of heel clearance with known peak heights and times. |
| 2. Sensor simulation | Apply bias, noise, spikes and dropouts using a recorded seed. |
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
g++ -std=c++17 -Wall -Wextra -Iinclude src/SprintSimulator.cpp src/SensorModel.cpp src/MovingAverageFilter.cpp src/PiecewiseLinearCalibrator.cpp src/TrialCsv.cpp src/main.cpp -o sprint_demo.exe
.\sprint_demo.exe
.\sprint_demo.exe --replay
g++ -std=c++17 -Wall -Wextra -Iinclude src/SprintSimulator.cpp tests/test_simulator.cpp -o test_simulator.exe
.\test_simulator.exe
g++ -std=c++17 -Wall -Wextra -Iinclude src/SprintSimulator.cpp src/SensorModel.cpp tests/test_sensor.cpp -o test_sensor.exe
.\test_sensor.exe
g++ -std=c++17 -Wall -Wextra -Iinclude src/SprintSimulator.cpp src/SensorModel.cpp src/MovingAverageFilter.cpp tests/test_filter.cpp -o test_filter.exe
.\test_filter.exe
g++ -std=c++17 -Wall -Wextra -Iinclude src/SensorModel.cpp src/MovingAverageFilter.cpp src/PiecewiseLinearCalibrator.cpp tests/test_calibration.cpp -o test_calibration.exe
.\test_calibration.exe
g++ -std=c++17 -Wall -Wextra -Iinclude src/PiecewiseLinearCalibrator.cpp src/TrialCsv.cpp tests/test_csv.cpp -o test_csv.exe
.\test_csv.exe
```

With CMake 3.16 or newer and a single-configuration generator, use

```sh
cmake -S . -B build
cmake --build build
(cd build && ctest --output-on-failure)
./build/sprint_demo
./build/sprint_demo --replay
```
