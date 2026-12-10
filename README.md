# FlightController

![CI](https://github.com/GasperOberstar/FlightController/actions/workflows/ci.yml/badge.svg)

A from-scratch FPV quadcopter flight controller in C++17, developed host-first:
the control core is pure, hardware-independent C++ that is built, unit-tested
and simulated on a PC before any microcontroller is involved.

> **Status:** early development. Nothing flies yet. The rate loop is built and
> validated in simulation; attitude estimation is next.

## Goals

- Learn how flight controllers actually work by writing every flight-critical
  piece myself (filters, PID, attitude math, mixer).
- Keep `core/` portable and deterministic: no heap allocation, no exceptions,
  no RTTI, no hardware headers, float-only math.
- Validate everything in simulation (noise, bias, latency) before touching
  hardware.

## Architecture

    IMU -> AHRS (quaternion) -> angle controller -> 3x rate PID -> mixer -> motors
                                  (outer loop)      (inner loop)

- Acro mode skips the angle loop: the stick gives body rates directly.
- The mixer takes normalized PID outputs (roll, pitch, yaw torque commands),
  never angles or quaternions.
- Conventions: body axes FRD (x forward, y right, z down), world axes NED,
  Hamilton quaternions `(w, x, y, z)`, angles in radians, rates in rad/s.

## Repository layout

| Path         | Purpose                                                                 |
|--------------|-------------------------------------------------------------------------|
| `core/`      | Flight code, namespace `fc`, library `fc_core`                          |
| `sim/`       | Plant and sensor models plus the loop executable, namespace `sim`       |
| `tests/`     | GoogleTest unit tests for core and sim                                  |
| `docs/`      | Design notes per module (`pt1.md`, `pid.md`, `mixer.md`)                |
| `tools/`     | Python plotting scripts                                                 |
| `sim_output/`| Generated CSV and PNG output (gitignored)                               |

`core/` never includes anything from `sim/` or `tests/`. The simulator depends
on the core, not the other way round.

## Modules

| Module        | Description                                                                                   |
|---------------|-----------------------------------------------------------------------------------------------|
| `fc::Pt1`     | First-order low-pass filter (backward Euler), invalid parameters rejected                     |
| `fc::Pid`     | Single-axis PID: D on measurement, filtered D and feedforward, integrator and output clamps   |
| `fc::mix`     | Quad-X mixer with axis scaling and uniform-shift saturation handling                          |
| `fc::Vec3`, `fc::Quat` | Attitude math (Hamilton convention)                                                  |
| `sim::Plant`  | Single-axis rotational plant with motor lag                                                   |
| `sim::GyroModel` | Gyro sensor model: delay, bias and Gaussian noise                                          |

Design decisions and known gaps are written up in [`docs/`](docs/).

## Building

Requirements: CMake 3.20+, a C++17 compiler (GCC or Clang) and Ninja
(optional). On Windows I use MSYS2 MINGW64.

```
cmake -B build -G Ninja
cmake --build build
ctest --test-dir build --output-on-failure
```

Run a subset of the tests:

```
build/tests/fc_tests.exe --gtest_filter=Pid.*
```

Compiler flags for the core: `-Wall -Wextra -Wconversion -Wdouble-promotion`,
and `-fno-exceptions -fno-rtti -fno-math-errno`. `-ffast-math` must never be
used: the input validation relies on IEEE NaN and infinity semantics.

## Running the rate-loop simulation

```
mkdir -p sim_output
build/sim/rate_loop_sim.exe
python tools/plot_rate_loop.py sim_output/rate_loop.csv
```

The loop is plant, sensor model, gyro low-pass, PID, plant. The plot shows the
setpoint, true rate, noisy measurement, filtered gyro and the PID command.
Plotting needs Python with `matplotlib` and `numpy`.

## Design principles

- **Reject, don't clamp, invalid configuration.** Setters return `bool` and
  leave state unchanged on failure.
- **Bad samples never change state.** Non-finite inputs are ignored, so one
  NaN cannot poison an integrator or filter.
- **Accept-list checks** (`!(x > 0 && ...)`) so NaN fails validation.
- **Test first**, with expected values derived by hand and tests checked by
  deliberately breaking the code.

## Roadmap

- [x] CMake skeleton, GoogleTest, CI
- [x] PT1 low-pass filter
- [x] PID with D filter, feedforward and output limit
- [x] Quad-X mixer with saturation handling
- [x] Single-axis plant and gyro sensor model, closed-loop rate simulation
- [x] Vec3 and quaternion math
- [ ] Mahony attitude estimator with simulated accelerometer
- [ ] Angle controller (quaternion error to rate setpoints)
- [ ] Conditional integration using the mixer's saturation flag
- [ ] Single `configure(...)` for the PID, failsafe counters
- [ ] Mixer idle and minimum motor command
- [ ] Three-axis plant and full closed-loop simulation
- [ ] Hardware abstraction layer and first MCU target (DShot output)

## License

MIT. See [LICENSE](LICENSE).