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
 *
 * The controller's state is shared between PidController objects constructed
 * from one another, which lets subclasses (such as Lift) wrap an existing
 * controller without duplicating its state or task.
 */
class PidController {
public:
    using Measurement = std::function<double()>;
    using Output = std::function<void(double)>;

    PidController(PidConfig config, Measurement measure, Output apply, const char* name = "PID")
        : state_(std::make_shared<State>(config, std::move(measure), std::move(apply), name)) {}

    /** @brief Share the state of another controller. */
    explicit PidController(PidController& other) : state_(other.state_) {
        state_->owners.fetch_add(1);
    }

    ~PidController() {
        if (state_->owners.fetch_sub(1) == 1) stop();
    }

    PidController(const PidController&) = delete;
    PidController& operator=(const PidController&) = delete;

    /** @brief Spawn the background task. Idempotent. */
    void start() {
        if (state_->task) return;
        state_->running.store(true);
        auto state = state_;
        state_->task = std::make_unique<pros::Task>([state] { taskLoop(state); }, state->name);
    }

    /** @brief Stop and destroy the background task. Idempotent. */
    void stop() {
        if (!state_->task) return;
        state_->running.store(false);
        state_->task->remove();
        state_->task.reset();
    }

    bool isRunning() const { return state_->task != nullptr; }

    void setConfig(const PidConfig& config) {
        state_->mutex.take();
        state_->config = config;
        state_->mutex.give();
    }

    PidConfig getConfig() const {
        state_->mutex.take();
        PidConfig config = state_->config;
        state_->mutex.give();
        return config;
    }

    /** @brief Set the target and clear integral/derivative/settled state. */
    void setTarget(double target) {
        state_->mutex.take();
        state_->target = target;
        state_->integral = 0.0;
        state_->prevError = 0.0;
        state_->derivativeFiltered = 0.0;
        state_->prevTime = 0;
        state_->settling = false;
        state_->settled = false;
        state_->mutex.give();
    }

    double getTarget() const {
        state_->mutex.take();
        double target = state_->target;
        state_->mutex.give();
        return target;
    }

    void setEnabled(bool enabled) {
        state_->mutex.take();
        state_->enabled = enabled;
        state_->mutex.give();
    }

    bool isEnabled() const {
        state_->mutex.take();
        bool enabled = state_->enabled;
        state_->mutex.give();
        return enabled;
    }

    /** @brief Clear integral, derivative, timing, and settle state. */
    void reset() {
        state_->mutex.take();
        state_->integral = 0.0;
        state_->prevError = 0.0;
        state_->derivativeFiltered = 0.0;
        state_->prevTime = 0;
        state_->settling = false;
        state_->settled = false;
        state_->output = 0.0;
        state_->error = 0.0;
        state_->mutex.give();
    }

    bool isSettled() const {
        state_->mutex.take();
        bool settled = state_->settled;
        state_->mutex.give();
        return settled;
    }

    double getOutput() const {
        state_->mutex.take();
        double output = state_->output;
        state_->mutex.give();
        return output;
    }

    double getError() const {
        state_->mutex.take();
        double error = state_->error;
        state_->mutex.give();
        return error;
    }

    /** @brief Read the current process value from the measurement callback. */
    double getMeasurement() const {
        return state_->measure ? state_->measure() : 0.0;
    }

    /** @brief Run one PID iteration. Called by the task; safe to call manually. */
    void update() {
        updateState(*state_);
    }

private:
    struct State {
        State(PidConfig config, Measurement measure, Output apply, const char* name)
            : config(config), measure(std::move(measure)), apply(std::move(apply)), name(name) {}

        mutable pros::Mutex mutex;
        PidConfig config;
        Measurement measure;
        Output apply;
        const char* name;

        std::unique_ptr<pros::Task> task;
        std::atomic<bool> running{false};
        std::atomic<int> owners{1};

        double target = 0.0;
        bool enabled = true;
        double integral = 0.0;
        double prevError = 0.0;
        double derivativeFiltered = 0.0;
        uint32_t prevTime = 0;
        bool settling = false;
        uint32_t settleStart = 0;
        bool settled = false;
        double output = 0.0;
        double error = 0.0;
    };

    static void taskLoop(std::shared_ptr<State> state) {
        while (state->running.load()) {
            updateState(*state);

            uint32_t period;
            state->mutex.take();
            period = state->config.period;
            state->mutex.give();

            pros::Task::delay(period);
        }
    }

    static void updateState(State& state) {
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

        state.mutex.take();
        cfg = state.config;
        target = state.target;
        enabled = state.enabled;
        integral = state.integral;
        prevError = state.prevError;
        derivativeFiltered = state.derivativeFiltered;
        prevTime = state.prevTime;
        settling = state.settling;
        settleStart = state.settleStart;
        settled = state.settled;
        state.mutex.give();

        if (!enabled) return;

        const double measurement = state.measure ? state.measure() : 0.0;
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

        state.mutex.take();
        state.integral = integral;
        state.prevError = error;
        state.derivativeFiltered = derivativeFiltered;
        state.prevTime = now;
        state.settling = settling;
        state.settleStart = settleStart;
        state.settled = settled;
        state.output = output;
        state.error = error;
        state.mutex.give();

        if (state.apply) state.apply(output);
    }

    std::shared_ptr<State> state_;
};

} // namespace auralib
