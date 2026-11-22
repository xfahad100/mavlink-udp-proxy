#pragma once
#include "wire.hpp"
#include "timing.hpp"

namespace navbridge {
// Existing fault bits 0..4 retain their meanings. This adds diagnostics only;
// the VNAV v2 payload and every acceptance threshold are unchanged.
constexpr uint32_t FaultSensorTime = 1;
constexpr uint32_t FaultCaptureTime = 32;
struct HealthLimits {
    double warmup_s = 2, recovery_s = 2, failure_s = 2;
    double max_age_s = 0.2, max_imu_gap_s = 0.025, max_feature_gap_s = 0.15;
    double max_speed = 15, max_accel = 25, max_gyro = 8, max_acc_bias = 2.5, max_gyro_bias = 0.5;
    double max_position_error = 0.5, max_attitude_step = 0.5, max_residual_rms = 5;
    int min_features = 15, min_stereo = 10;
    double min_survival = 0.3;
};
class HealthMachine {
    double good_since = -1, bad_since = -1;

  public:
    enum class IdleAction { None, Status, Reset };
    HealthLimits limits;
    State state = State::Waiting;
    uint32_t generation = 0, resets = 0;
    void reset() {
        ++generation;
        ++resets;
        state = State::Reinitializing;
        good_since = bad_since = -1;
    }
    bool update(double now, bool sensors, bool nonlinear, bool good, bool hard = false) {
        if (hard) {
            state = State::Failed;
            good_since = -1;
            return true;
        }
        if (!sensors || !good) {
            good_since = -1;
            if (bad_since < 0)
                bad_since = now;
            if (state == State::Healthy || state == State::Warming || nonlinear)
                state = State::Degraded;
            else if (state != State::Reinitializing)
                state = sensors ? State::Initializing : State::Waiting;
            if (nonlinear && now - bad_since >= limits.failure_s) {
                state = State::Failed;
                return true;
            }
            return false;
        }
        bad_since = -1;
        if (!nonlinear) {
            state = State::Initializing;
            good_since = -1;
            return false;
        }
        if (state == State::Healthy)
            return false;
        if (good_since < 0)
            good_since = now;
        const double dwell = state == State::Degraded ? limits.recovery_s : limits.warmup_s;
        if (now - good_since >= dwell)
            state = State::Healthy;
        else if (state != State::Degraded)
            state = State::Warming;
        return false;
    }
    IdleAction check_idle(double now, bool sensors, bool nonlinear, bool capture_recent) {
        // Waiting for another frame is not a new failed estimator observation.
        // Only solved measurements may advance warmup/recovery. Actual input
        // loss or an expired solved capture still follows normal failure logic.
        if (sensors && capture_recent)
            return IdleAction::None;
        return update(now, sensors, nonlinear, false) ? IdleAction::Reset : IdleAction::Status;
    }
};
} // namespace navbridge
