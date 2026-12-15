#pragma once

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <functional>
#include <memory>
#include <utility>

#include "pros/rtos.hpp"

namespace auralib {

/**
 * @brief Tunable parameters for a PidController.
 *
 * All gains and limits are plain doubles so the same controller can drive
 * motors, lift positions, flywheels, etc. A value of 0 disables the optional
 * feature it belongs to (integral limit, derivative filter, deadband, tolerance).
 */
struct PidConfig {
    double kP = 0.0;
    double kI = 0.0;
    double kD = 0.0;

    double integralLimit = 0.0;    // max |integral|; <= 0 disables clamping
    double outputMin = -127.0;     // lower output clamp
    double outputMax = 127.0;      // upper output clamp

    double derivativeFilter = 0.0; // 0 = off; (0, 1) = low-pass alpha
    double deadband = 0.0;         // |error| below this is treated as 0
    double tolerance = 0.0;        // |error| within this counts as settled; <= 0 disables
    uint32_t settleTime = 0;       // ms within tolerance before isSettled() is true

    uint32_t period = 10;          // background task period in ms
    bool resetIntegralOnSignFlip = false;
};

/**
 * @brief Generic asynchronous PID controller.
 *
 * Decoupled from hardware through two callbacks:
 *   - Measurement: returns the current process value (e.g. motor position).
 *   - Output:      applies the computed control signal (e.g. motor voltage).
 *
 * Call start() to spawn the background PROS task. The task runs update() every
 * config.period milliseconds until stop() is called (or the object is destroyed).
 * update() is also public so the controller can be stepped manually in tests.
 */
class PidController {
public:
    using Measurement = std::function<double()>;
    using Output = std::function<void(double)>;

    PidController(PidConfig config, Measurement measure, Output apply, const char* name = "PID")
        : config_(config), measure_(std::move(measure)), apply_(std::move(apply)), name_(name) {}

    ~PidController() { stop(); }

    PidController(const PidController&) = delete;
    PidController& operator=(const PidController&) = delete;

    /** @brief Spawn the background task. Idempotent. */
    void start() {
        if (task_) return;
        running_.store(true);
        task_ = std::make_unique<pros::Task>([this] { taskLoop(); }, name_);
    }

    /** @brief Stop and destroy the background task. Idempotent. */
    void stop() {
        if (!task_) return;
        running_.store(false);
        task_->remove();
        task_.reset();
    }

    bool isRunning() const { return task_ != nullptr; }

    void setConfig(const PidConfig& config) {
        mutex_.take();
        config_ = config;
        mutex_.give();
    }

    PidConfig getConfig() const {
        mutex_.take();
        PidConfig config = config_;
        mutex_.give();
        return config;
    }

    /** @brief Set the target and clear integral/derivative/settled state. */
    void setTarget(double target) {
        mutex_.take();
        target_ = target;
        integral_ = 0.0;
        prevError_ = 0.0;
        derivativeFiltered_ = 0.0;
        prevTime_ = 0;
        settling_ = false;
        settled_ = false;
        mutex_.give();
    }

    double getTarget() const {
        mutex_.take();
        double target = target_;
        mutex_.give();
        return target;
    }

    void setEnabled(bool enabled) {
        mutex_.take();
        enabled_ = enabled;
        mutex_.give();
    }

    bool isEnabled() const {
        mutex_.take();
        bool enabled = enabled_;
        mutex_.give();
        return enabled;
    }

    /** @brief Clear integral, derivative, timing, and settle state. */
    void reset() {
        mutex_.take();
        integral_ = 0.0;
        prevError_ = 0.0;
        derivativeFiltered_ = 0.0;
        prevTime_ = 0;
        settling_ = false;
        settled_ = false;
        output_ = 0.0;
        error_ = 0.0;
        mutex_.give();
    }

    bool isSettled() const {
        mutex_.take();
        bool settled = settled_;
        mutex_.give();
        return settled;
    }

    double getOutput() const {
        mutex_.take();
        double output = output_;
        mutex_.give();
        return output;
    }

    double getError() const {
        mutex_.take();
        double error = error_;
        mutex_.give();
        return error;
    }

    /** @brief Run one PID iteration. Called by the task; safe to call manually. */
    void update() {
        PidConfig cfg;
        double target;
        bool enabled;
        double integral;
        double prevError;
        double derivativeFiltered;
        uint32_t prevTime;
        bool settling;
        uint32_t settleStart;
        bool settled;

        mutex_.take();
        cfg = config_;
        target = target_;
        enabled = enabled_;
        integral = integral_;
        prevError = prevError_;
        derivativeFiltered = derivativeFiltered_;
        prevTime = prevTime_;
        settling = settling_;
        settleStart = settleStart_;
        settled = settled_;
        mutex_.give();

        if (!enabled) return;

        const double measurement = measure_ ? measure_() : 0.0;
        const uint32_t now = pros::millis();

        double dt = (prevTime == 0) ? (cfg.period / 1000.0) : (now - prevTime) / 1000.0;
        if (dt <= 0.0) dt = cfg.period / 1000.0;

        double error = target - measurement;
        if (cfg.deadband > 0.0 && std::fabs(error) < cfg.deadband) error = 0.0;

        if (cfg.resetIntegralOnSignFlip && error != 0.0 && prevError != 0.0 &&
            ((error > 0.0) != (prevError > 0.0))) {
            integral = 0.0;
        }
        integral += error * dt;
        if (cfg.integralLimit > 0.0) {
            integral = std::clamp(integral, -cfg.integralLimit, cfg.integralLimit);
        }

        double derivative = (error - prevError) / dt;
        if (cfg.derivativeFilter > 0.0 && cfg.derivativeFilter < 1.0) {
            derivativeFiltered =
                cfg.derivativeFilter * derivative + (1.0 - cfg.derivativeFilter) * derivativeFiltered;
            derivative = derivativeFiltered;
        } else {
            derivativeFiltered = derivative;
        }

        double output = cfg.kP * error + cfg.kI * integral + cfg.kD * derivative;
        output = std::clamp(output, cfg.outputMin, cfg.outputMax);

        if (cfg.tolerance > 0.0 && std::fabs(error) <= cfg.tolerance) {
            if (!settling) {
                settling = true;
                settleStart = now;
            }
            settled = (now - settleStart) >= cfg.settleTime;
        } else {
            settling = false;
            settled = false;
        }

        mutex_.take();
        integral_ = integral;
        prevError_ = error;
        derivativeFiltered_ = derivativeFiltered;
        prevTime_ = now;
        settling_ = settling;
        settleStart_ = settleStart;
        settled_ = settled;
        output_ = output;
        error_ = error;
        mutex_.give();

        if (apply_) apply_(output);
    }

private:
    void taskLoop() {
        while (running_.load()) {
            update();

            uint32_t period;
            mutex_.take();
            period = config_.period;
            mutex_.give();

            pros::Task::delay(period);
        }
    }

    mutable pros::Mutex mutex_;
    PidConfig config_;
    Measurement measure_;
    Output apply_;
    const char* name_;

    std::unique_ptr<pros::Task> task_;
    std::atomic<bool> running_{false};

    double target_ = 0.0;
    bool enabled_ = true;
    double integral_ = 0.0;
    double prevError_ = 0.0;
    double derivativeFiltered_ = 0.0;
    uint32_t prevTime_ = 0;
    bool settling_ = false;
    uint32_t settleStart_ = 0;
    bool settled_ = false;
    double output_ = 0.0;
    double error_ = 0.0;
};

} // namespace auralib
