#pragma once

#include "auralib/hardware_config.h"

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

// All heights are in the same units as cascade_pid's measurement
// (motor encoder degrees, see hardware_config.h).
struct LiftConfig {
    double alliance_base = 0.0;
    double neutral_base = 0.0;
    double centre_base = 0.0;

    double cup_offset = 0.0;  // added for LoadType::CupDown
    double stack_step = 0.0;  // added per RaiseHeight level
};

// Tune these values (motor degrees).
inline LiftConfig lift_config{
    .alliance_base = 0.0,
    .neutral_base = 0.0,
    .centre_base = 0.0,
    .cup_offset = 0.0,
    .stack_step = 0.0,
};

class Lift {
public:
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
        cascade_pid.setTarget(targetHeight(goal, load, height));
        cascade_pid.setEnabled(true);
    }

    // Return to the fully-down position.
    void lower() {
        cascade_pid.setTarget(0.0);
        cascade_pid.setEnabled(true);
    }

    // Hold the current height (used when leaving manual control).
    void hold() {
        cascade_pid.setTarget(cascade_motors.get_position());
        cascade_pid.setEnabled(true);
    }

    // Establish the current (fully-down) position as zero.
    // Call once in initialize() while the cascade is fully down.
    void zero() {
        cascade_motors.tare_position_all();
        cascade_pid.setTarget(0.0);
    }

    bool isSettled() const { return cascade_pid.isSettled(); }
    double currentHeight() const { return cascade_motors.get_position(); }
};

inline Lift lift;
