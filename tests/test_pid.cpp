// SPDX-License-Identifier: MIT
// Dependency-free unit tests (run via CTest).

#include <cmath>
#include <cstdio>
#include <functional>
#include <string>
#include <vector>

#include "pid/pid_controller.hpp"

namespace {

int g_failures = 0;

#define EXPECT_NEAR(a, b, tol)                                                              \
    do {                                                                                    \
        const double _a = (a), _b = (b);                                                    \
        if (std::abs(_a - _b) > (tol)) {                                                    \
            std::printf("  FAIL %s:%d  %s = %.9g, expected %.9g\n", __FILE__, __LINE__, #a, \
                        _a, _b);                                                            \
            ++g_failures;                                                                   \
        }                                                                                   \
    } while (0)

#define EXPECT_TRUE(c)                                                          \
    do {                                                                        \
        if (!(c)) {                                                             \
            std::printf("  FAIL %s:%d  expected: %s\n", __FILE__, __LINE__, #c); \
            ++g_failures;                                                       \
        }                                                                       \
    } while (0)

using pid::AntiWindup;
using pid::Config;
using pid::PidController;

void proportionalOnly() {
    Config c;
    c.kp = 2.0;
    PidController pid(c);
    EXPECT_NEAR(pid.update(10.0, 4.0, 0.01), 12.0, 1e-12);
}

void integralAccumulates() {
    Config c;
    c.kp = 0.0;
    c.ki = 1.0;
    c.anti_windup = AntiWindup::None;
    PidController pid(c);
    // Forward Euler: output at step k uses integral from steps < k.
    for (int i = 0; i < 100; ++i) pid.update(1.0, 0.0, 0.01);
    EXPECT_NEAR(pid.update(1.0, 0.0, 0.01), 1.0, 1e-9);
}

void noDerivativeKickOnSetpointStep() {
    Config c;
    c.kp = 0.0;
    c.kd = 1.0;
    PidController pid(c);
    pid.update(0.0, 0.0, 0.01);
    EXPECT_NEAR(pid.update(100.0, 0.0, 0.01), 0.0, 1e-12);  // measurement unchanged
}

void derivativeOnMeasurement() {
    Config c;
    c.kp = 0.0;
    c.kd = 0.5;
    PidController pid(c);
    pid.update(0.0, 0.0, 0.1);
    EXPECT_NEAR(pid.update(0.0, 1.0, 0.1), -5.0, 1e-12);  // -Kd * dy/dt
}

void derivativeFilterAttenuates() {
    Config c;
    c.kp = 0.0;
    c.kd = 0.5;
    c.tf = 0.1;
    PidController pid(c);
    pid.update(0.0, 0.0, 0.1);
    const double filtered = pid.update(0.0, 1.0, 0.1);
    EXPECT_NEAR(filtered, -2.5, 1e-12);  // Kd/(Tf+dt) * dy
}

void firstSampleHasNoDerivativeSpike() {
    Config c;
    c.kp = 0.0;
    c.kd = 10.0;
    PidController pid(c);
    EXPECT_NEAR(pid.update(0.0, 50.0, 0.01), 0.0, 1e-12);
}

void outputSaturates() {
    Config c;
    c.kp = 100.0;
    c.output_min = -1.0;
    c.output_max = 1.0;
    PidController pid(c);
    EXPECT_NEAR(pid.update(10.0, 0.0, 0.01), 1.0, 1e-12);
    EXPECT_TRUE(pid.terms().saturated);
    EXPECT_NEAR(pid.update(-10.0, 0.0, 0.01), -1.0, 1e-12);
}

void rateLimit() {
    Config c;
    c.kp = 100.0;
    c.output_rate_limit = 10.0;  // units/s
    PidController pid(c);
    EXPECT_NEAR(pid.update(1.0, 0.0, 0.01), 0.1, 1e-12);
    EXPECT_NEAR(pid.update(1.0, 0.0, 0.01), 0.2, 1e-12);
}

double windupRecoverySteps(AntiWindup mode) {
    Config c;
    c.kp = 1.0;
    c.ki = 10.0;
    c.output_min = -1.0;
    c.output_max = 1.0;
    c.anti_windup = mode;
    PidController pid(c);
    // Hold a large error while saturated for 2 s.
    for (int i = 0; i < 200; ++i) pid.update(10.0, 0.0, 0.01);
    // Error reverses: count steps until output leaves the upper limit.
    int steps = 0;
    while (pid.update(-1.0, 0.0, 0.01) >= 1.0 && steps < 100000) ++steps;
    return steps;
}

void antiWindupRecoversFaster() {
    const double none = windupRecoverySteps(AntiWindup::None);
    const double clamp = windupRecoverySteps(AntiWindup::Clamping);
    const double back = windupRecoverySteps(AntiWindup::BackCalculation);
    EXPECT_TRUE(none > 100);
    EXPECT_TRUE(clamp < 5);
    EXPECT_TRUE(back < 5);
}

void bumplessTransfer() {
    Config c;
    c.kp = 2.0;
    c.ki = 1.0;
    c.kd = 0.1;
    PidController pid(c);
    pid.initialize(5.0, 3.0, 7.5);
    EXPECT_NEAR(pid.update(5.0, 3.0, 0.01), 7.5, 1e-12);
}

void invalidDtHoldsOutput() {
    Config c;
    c.kp = 1.0;
    PidController pid(c);
    const double u = pid.update(2.0, 0.0, 0.01);
    EXPECT_NEAR(pid.update(100.0, 0.0, 0.0), u, 1e-12);
    EXPECT_NEAR(pid.update(100.0, 0.0, -1.0), u, 1e-12);
    EXPECT_NEAR(pid.update(100.0, 0.0, std::nan("")), u, 1e-12);
}

void closedLoopConverges() {
    // First-order plant tau*dy/dt = -y + u, zero steady-state error with PI.
    Config c;
    c.kp = 2.0;
    c.ki = 5.0;
    PidController pid(c);
    double y = 0.0;
    const double dt = 0.001, tau = 0.5;
    for (int i = 0; i < 10000; ++i) {
        const double u = pid.update(1.0, y, dt);
        y += dt * (-y + u) / tau;
    }
    EXPECT_NEAR(y, 1.0, 1e-6);
}

}  // namespace

int main() {
    const std::vector<std::pair<std::string, std::function<void()>>> tests = {
        {"proportionalOnly", proportionalOnly},
        {"integralAccumulates", integralAccumulates},
        {"noDerivativeKickOnSetpointStep", noDerivativeKickOnSetpointStep},
        {"derivativeOnMeasurement", derivativeOnMeasurement},
        {"derivativeFilterAttenuates", derivativeFilterAttenuates},
        {"firstSampleHasNoDerivativeSpike", firstSampleHasNoDerivativeSpike},
        {"outputSaturates", outputSaturates},
        {"rateLimit", rateLimit},
        {"antiWindupRecoversFaster", antiWindupRecoversFaster},
        {"bumplessTransfer", bumplessTransfer},
        {"invalidDtHoldsOutput", invalidDtHoldsOutput},
        {"closedLoopConverges", closedLoopConverges},
    };
    for (const auto& [name, fn] : tests) {
        const int before = g_failures;
        fn();
        std::printf("[%s] %s\n", g_failures == before ? "PASS" : "FAIL", name.c_str());
    }
    std::printf("\n%d failure(s)\n", g_failures);
    return g_failures == 0 ? 0 : 1;
}
