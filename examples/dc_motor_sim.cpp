// SPDX-License-Identifier: MIT
//
// Closed-loop DC motor speed control with actuator saturation.
// Compares anti-windup strategies and writes results to CSV.
//
// Plant (RK4-integrated):  J * dw/dt = -b*w + K*u - tau_load
// Actuator: voltage limited to +/- 11 V.

#include <algorithm>
#include <array>
#include <cstdio>
#include <fstream>
#include <iostream>
#include <random>
#include <string>

#include "pid/pid_controller.hpp"

namespace {

struct Motor {
    double J = 0.01;   // inertia [kg m^2]
    double b = 0.1;    // viscous friction [N m s]
    double K = 0.5;    // torque constant [N m / V]
    double w = 0.0;    // speed [rad/s]

    double deriv(double w_, double u, double load) const { return (-b * w_ + K * u - load) / J; }

    void step(double u, double load, double h) {
        const double k1 = deriv(w, u, load);
        const double k2 = deriv(w + 0.5 * h * k1, u, load);
        const double k3 = deriv(w + 0.5 * h * k2, u, load);
        const double k4 = deriv(w + h * k3, u, load);
        w += h / 6.0 * (k1 + 2 * k2 + 2 * k3 + k4);
    }
};

double setpoint(double t) {
    if (t < 0.1) return 0.0;
    if (t < 3.0) return 50.0;  // demands ~10 V steady state, saturates during transient
    return 20.0;
}

double loadTorque(double t) { return (t >= 4.5) ? 1.0 : 0.0; }  // step load disturbance

}  // namespace

int main(int argc, char** argv) {
    const std::string out_path = (argc > 1) ? argv[1] : "dc_motor_sim.csv";

    constexpr double dt = 0.001;  // 1 kHz controller
    constexpr double t_end = 7.0;

    pid::Config base;
    base.kp = 0.4;
    base.ki = 8.0;
    base.kd = 0.004;
    base.tf = 0.002;  // derivative filter
    base.output_min = -11.0;
    base.output_max = 11.0;

    const std::array<pid::AntiWindup, 3> modes{pid::AntiWindup::None, pid::AntiWindup::Clamping,
                                               pid::AntiWindup::BackCalculation};

    std::array<pid::PidController, 3> ctrls{pid::PidController(base), pid::PidController(base),
                                            pid::PidController(base)};
    std::array<Motor, 3> motors{};
    for (std::size_t i = 0; i < modes.size(); ++i) {
        pid::Config c = base;
        c.anti_windup = modes[i];
        ctrls[i] = pid::PidController(c);
    }

    std::mt19937 rng(42);
    std::normal_distribution<double> noise(0.0, 0.05);  // encoder noise [rad/s]

    std::ofstream csv(out_path);
    csv << "t,r,load,y_none,u_none,y_clamp,u_clamp,y_backcalc,u_backcalc\n";

    std::array<double, 3> peak{};
    for (double t = 0.0; t <= t_end + 1e-9; t += dt) {
        const double r = setpoint(t);
        const double load = loadTorque(t);
        const double n = noise(rng);  // same noise sample for a fair comparison

        csv << t << ',' << r << ',' << load;
        for (std::size_t i = 0; i < modes.size(); ++i) {
            const double u = ctrls[i].update(r, motors[i].w + n, dt);
            motors[i].step(u, load, dt);
            if (t < 3.0) peak[i] = std::max(peak[i], motors[i].w);
            csv << ',' << motors[i].w << ',' << u;
        }
        csv << '\n';
    }

    const char* names[] = {"None", "Clamping", "Back-calculation"};
    std::cout << "Wrote " << out_path << "\nOvershoot on 50 rad/s step:\n";
    for (std::size_t i = 0; i < modes.size(); ++i) {
        std::printf("  %-17s %5.1f %%\n", names[i], 100.0 * (peak[i] - 50.0) / 50.0);
    }
    return 0;
}
