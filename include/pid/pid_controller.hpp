// SPDX-License-Identifier: MIT
#pragma once

#include <limits>

namespace pid {

/// Anti-windup strategy used when the actuator saturates.
enum class AntiWindup {
    None,            ///< Integrator runs freely (for comparison only).
    Clamping,        ///< Conditional integration: freeze integrator when saturated and error pushes further.
    BackCalculation  ///< Bleed integrator with gain Kt * (u_sat - u_unsat).
};

/// Controller configuration.
///
/// Implements the ISA/parallel form with practical refinements:
///
///   u = Kp*(b*r - y) + I + D
///   dI/dt = Ki*e + Kt*(u_sat - u)               (back-calculation)
///   D = -Kd * s/(1 + s*Tf) * y                  (derivative on measurement, filtered)
///
/// Discretized with forward Euler for the integrator and backward Euler for the
/// derivative filter (unconditionally stable for any dt > 0).
struct Config {
    double kp = 1.0;   ///< Proportional gain.
    double ki = 0.0;   ///< Integral gain [1/s].
    double kd = 0.0;   ///< Derivative gain [s].

    /// Derivative low-pass filter time constant [s]. 0 disables filtering.
    /// A common choice is Tf = (Kd/Kp)/N with N in [5, 20].
    double tf = 0.0;

    /// Setpoint weight on the proportional term (0..1). b < 1 reduces overshoot
    /// on setpoint steps without changing disturbance rejection.
    double setpoint_weight = 1.0;

    double output_min = -std::numeric_limits<double>::infinity();
    double output_max = std::numeric_limits<double>::infinity();

    /// Maximum output slew rate [units/s]. Infinity disables rate limiting.
    double output_rate_limit = std::numeric_limits<double>::infinity();

    AntiWindup anti_windup = AntiWindup::BackCalculation;

    /// Back-calculation tracking gain [1/s]. If <= 0, defaults to Kt = Ki/Kp
    /// (i.e. 1/Ti), a common robust choice (Astrom & Hagglund).
    double kt = 0.0;
};

/// Snapshot of internal terms, useful for logging and tuning.
struct Terms {
    double p = 0.0;
    double i = 0.0;
    double d = 0.0;
    double unsaturated = 0.0;
    double output = 0.0;
    bool saturated = false;
};

/// Discrete-time PID controller suitable for embedded and simulation use.
///
/// - No dynamic allocation, no exceptions on the hot path.
/// - Derivative-on-measurement (no derivative kick on setpoint steps).
/// - Filtered derivative, output saturation, rate limiting.
/// - Anti-windup (clamping or back-calculation).
/// - Bumpless manual -> automatic transfer.
class PidController {
public:
    explicit PidController(const Config& config);

    /// Compute the control output.
    /// @param setpoint    reference r
    /// @param measurement process variable y
    /// @param dt          sample time [s], must be > 0
    /// @return saturated control output u
    double update(double setpoint, double measurement, double dt);

    /// Reset integrator, filter state and history.
    void reset();

    /// Initialize internal state so the next automatic output equals `output`
    /// (bumpless transfer from manual mode or another controller).
    void initialize(double setpoint, double measurement, double output);

    /// Update gains at runtime. The integrator state is preserved, so the
    /// output does not jump when Ki changes (integral stored as I, not sum(e)).
    void setGains(double kp, double ki, double kd);

    void setOutputLimits(double min, double max);

    const Config& config() const { return config_; }
    const Terms& terms() const { return terms_; }

private:
    double clamp(double v) const;
    double effectiveKt() const;

    Config config_;
    Terms terms_{};

    double integral_ = 0.0;
    double d_state_ = 0.0;          // filtered derivative term
    double prev_measurement_ = 0.0;
    double prev_output_ = 0.0;
    bool initialized_ = false;
};

}  // namespace pid
