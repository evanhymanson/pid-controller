# pid-controller

[![CI](https://github.com/evanhymanson/pid-controller/actions/workflows/ci.yml/badge.svg)](https://github.com/evanhymanson/pid-controller/actions/workflows/ci.yml)
![C++17](https://img.shields.io/badge/C%2B%2B-17-blue)
![License: MIT](https://img.shields.io/badge/license-MIT-green)

A discrete-time PID controller in modern C++ with the details that textbook PIDs leave out:
anti-windup, filtered derivative, derivative-on-measurement, saturation, rate limiting, and bumpless transfer.
It has no dependencies, does no heap allocation, and throws no exceptions on the hot path, so it fits embedded loops as well as simulation.

![Closed-loop response](docs/response.png)

*DC motor speed loop at 1 kHz with a ±11 V actuator limit, encoder noise, and a load-torque step at t = 4.5 s.
Without anti-windup the integrator keeps building up while the motor is maxed out,
so the speed overshoots by 10% and takes ~0.6 s longer to settle. Clamping and back-calculation keep overshoot under 3%.*

## Features

| Feature | Why it matters |
|---|---|
| **Anti-windup** (clamping or back-calculation) | Prevents integrator build-up when the actuator saturates. |
| **Derivative on measurement** | No derivative kick when the setpoint steps. |
| **Filtered derivative** (first-order, time constant `Tf`) | Keeps sensor noise from being amplified into the actuator. |
| **Setpoint weighting** `b` | Reduces setpoint overshoot without changing disturbance rejection. |
| **Output saturation + slew-rate limit** | Models real actuator limits. |
| **Bumpless transfer** (`initialize`) | Smooth manual-to-auto handover with no output jump. |
| **Safe gain changes** | The integral is stored as `I`, not `Σe`, so changing `Ki` at runtime doesn't bump the output. |
| **Robust to bad `dt`** | Zero, negative, or NaN sample times hold the last output. |

## Control law

```
u  = Kp·(b·r − y) + I + D

I[k+1] = I[k] + (Ki·e[k] + Kt·(u_sat[k] − u[k]))·dt        back-calculation
D[k]   = Tf/(Tf+dt)·D[k−1] − Kd/(Tf+dt)·(y[k] − y[k−1])     filtered derivative on y
```

The derivative filter is discretized with backward Euler, which is stable for any `dt > 0`.
The default tracking gain is `Kt = Ki/Kp` (that is, `1/Ti`), following Åström & Hägglund.

## Usage

```cpp
#include "pid/pid_controller.hpp"

pid::Config cfg;
cfg.kp = 0.4;
cfg.ki = 8.0;
cfg.kd = 0.004;
cfg.tf = 0.002;                              // derivative filter [s]
cfg.output_min = -11.0;
cfg.output_max =  11.0;
cfg.anti_windup = pid::AntiWindup::BackCalculation;

pid::PidController controller(cfg);

while (running) {
    double u = controller.update(setpoint, measurement, dt);
    actuator.command(u);
    // controller.terms() exposes P, I, D, unsaturated output, and the saturation flag for logging
}
```

## Build and test

```bash
cmake -S . -B build
cmake --build build
ctest --test-dir build --output-on-failure

# Run the example and regenerate the plot
./build/dc_motor_sim docs/dc_motor_sim.csv
python3 scripts/plot_sim.py docs/dc_motor_sim.csv docs/response.png
```

To use it in your own CMake project:

```cmake
add_subdirectory(pid-controller)
target_link_libraries(your_target PRIVATE pid::pid)
```

## Layout

```
include/pid/pid_controller.hpp   public API
src/pid_controller.cpp           implementation
tests/test_pid.cpp               unit tests (dependency-free, run via CTest)
examples/dc_motor_sim.cpp        RK4 DC-motor closed-loop sim comparing anti-windup modes
scripts/plot_sim.py              plotting
```

## References

- K. J. Åström and T. Hägglund, *Advanced PID Control*, ISA, 2006.
- K. J. Åström and R. M. Murray, *Feedback Systems*, 2nd ed., Princeton University Press, 2021.

## License

MIT
