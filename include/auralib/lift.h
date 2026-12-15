#pragma once

#include <functional>
#include <utility>

#include "auralib/pid/pid.h"
#include "pros/rtos.hpp"

// Scoring goal base heights.
enum class Goals {
    Alliance,
    Neutral,
    Centre
};

// Load currently carried by the cascade.
enum class LoadType {
    PinDown,
    CupDown
};

// Linear stack height increments. Explicit values keep the math stable if
// the enum is ever reordered.
enum class RaiseHeight : int {
    Stack_0 = 0,
    Stack_1 = 1,
    Stack_2 = 2,
    Stack_3 = 3,
    Stack_4 = 4,
    Stack_5 = 5,
    Stack_6 = 6
};

// All heights are in the same units as the PID measurement
// (motor encoder degrees, see hardware_config.h).
struct LiftConfig {
    double alliance_base = 0.0;
    double neutral_base = 0.0;
    double centre_base = 0.0;

    double cup_offset = 0.0;        // added for LoadType::CupDown
    double pin_score_offset = 0.0;  // lowered for LoadType::PinDown when scoring
    double stack_step = 0.0;        // added per RaiseHeight level
};

// Tune these values (motor degrees).
inline LiftConfig lift_config{
    .alliance_base = 0.0,
    .neutral_base = 0.0,
    .centre_base = 0.0,
    .cup_offset = 0.0,
    .pin_score_offset = 0.0,
    .stack_step = 0.0,
};

class Lift : public auralib::PidController {
public:
    using Tare = std::function<void()>;

    // Shares the state of the supplied controller; Lift does not own a
    // separate PID instance. The optional tare callback is invoked by zero().
    explicit Lift(auralib::PidController& pid, Tare tare = {})
        : auralib::PidController(pid), tare_(std::move(tare)) {}

    // Pure calculation; useful for debugging and tests.
    double targetHeight(Goals goal, LoadType load, RaiseHeight height) const {
        double base = 0.0;
        switch (goal) {
            case Goals::Alliance: base = lift_config.alliance_base; break;
            case Goals::Neutral:  base = lift_config.neutral_base;  break;
            case Goals::Centre:   base = lift_config.centre_base;   break;
        }

        const double load_offset =
            (load == LoadType::CupDown) ? lift_config.cup_offset : 0.0;
        const double stack_offset =
            lift_config.stack_step * static_cast<int>(height);

        return base + load_offset + stack_offset;
    }

    // Async: updates the PID target and returns immediately.
    void raiseToScore(Goals goal, LoadType load, RaiseHeight height) {
        setTarget(targetHeight(goal, load, height));
        setEnabled(true);
    }

    // Lowers the target to complete scoring.
    // If async is false, blocks until the lift reaches the target (isSettled()).
    void score(LoadType load_type, bool async = false) {
        const double offset = (load_type == LoadType::CupDown)
            ? lift_config.cup_offset
            : lift_config.pin_score_offset;

        setTarget(getTarget() - offset);
        setEnabled(true);

        if (!async) {
            while (!isSettled()) {
                pros::delay(10);
            }
        }
    }

    // Return to the fully-down position.
    void lower() {
        setTarget(0.0);
        setEnabled(true);
    }

    // Hold the current height (used when leaving manual control).
    void hold() {
        setTarget(getMeasurement());
        setEnabled(true);
    }

    // Establish the current (fully-down) position as zero.
    // Call once in initialize() while the cascade is fully down.
    void zero() {
        if (tare_) tare_();
        setTarget(0.0);
    }

    double currentHeight() const { return getMeasurement(); }

private:
    Tare tare_;
};
