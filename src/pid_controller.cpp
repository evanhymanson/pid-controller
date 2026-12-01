// SPDX-License-Identifier: MIT
#include "pid/pid_controller.hpp"

#include <algorithm>
#include <cmath>

namespace pid {

PidController::PidController(const Config& config) : config_(config) {
    if (config_.output_min > config_.output_max) {
        std::swap(config_.output_min, config_.output_max);
    }
}

double PidController::clamp(double v) const {
    return std::clamp(v, config_.output_min, config_.output_max);
}

double PidController::effectiveKt() const {
    if (config_.kt > 0.0) return config_.kt;
    if (config_.kp != 0.0 && config_.ki != 0.0) return std::abs(config_.ki / config_.kp);
    return 0.0;
}

double PidController::update(double setpoint, double measurement, double dt) {
    if (!(dt > 0.0) || !std::isfinite(dt)) {
        return prev_output_;  // ignore invalid samples, hold last output
    }

    if (!initialized_) {
        prev_measurement_ = measurement;  // avoid derivative spike on first sample
        initialized_ = true;
    }

    const double error = setpoint - measurement;

    // Proportional with setpoint weighting.
    const double p = config_.kp * (config_.setpoint_weight * setpoint - measurement);

    // Derivative on measurement with first-order low-pass (backward Euler):
    //   D_k = Tf/(Tf+dt) * D_{k-1} - Kd/(Tf+dt) * (y_k - y_{k-1})
    const double dy = measurement - prev_measurement_;
    const double denom = config_.tf + dt;
    d_state_ = (config_.tf / denom) * d_state_ - (config_.kd / denom) * dy;

    const double unsaturated = p + integral_ + d_state_;

    // Magnitude saturation, then slew-rate limiting.
    double output = clamp(unsaturated);
    if (std::isfinite(config_.output_rate_limit)) {
        const double max_step = config_.output_rate_limit * dt;
        output = std::clamp(output, prev_output_ - max_step, prev_output_ + max_step);
        output = clamp(output);
    }

    const bool saturated = (output != unsaturated);

    // Integrator update (applies to the next sample).
    switch (config_.anti_windup) {
        case AntiWindup::None:
            integral_ += config_.ki * error * dt;
            break;
        case AntiWindup::Clamping: {
            // Stop integrating if saturated and the error would drive further into saturation.
            const bool pushing_further = saturated && ((unsaturated > output && error > 0.0) ||
                                                       (unsaturated < output && error < 0.0));
            if (!pushing_further) integral_ += config_.ki * error * dt;
            break;
        }
        case AntiWindup::BackCalculation:
            integral_ += (config_.ki * error + effectiveKt() * (output - unsaturated)) * dt;
            break;
    }

    prev_measurement_ = measurement;
    prev_output_ = output;

    terms_ = Terms{p, integral_, d_state_, unsaturated, output, saturated};
    return output;
}

void PidController::reset() {
    integral_ = 0.0;
    d_state_ = 0.0;
    prev_measurement_ = 0.0;
    prev_output_ = 0.0;
    initialized_ = false;
    terms_ = Terms{};
}

void PidController::initialize(double setpoint, double measurement, double output) {
    const double p = config_.kp * (config_.setpoint_weight * setpoint - measurement);
    d_state_ = 0.0;
    integral_ = clamp(output) - p;  // next output reproduces `output` exactly
    prev_measurement_ = measurement;
    prev_output_ = clamp(output);
    initialized_ = true;
}

void PidController::setGains(double kp, double ki, double kd) {
    config_.kp = kp;
    config_.ki = ki;
    config_.kd = kd;
}

void PidController::setOutputLimits(double min, double max) {
    if (min > max) std::swap(min, max);
    config_.output_min = min;
    config_.output_max = max;
    integral_ = std::clamp(integral_, min, max);
    prev_output_ = clamp(prev_output_);
}

}  // namespace pid
