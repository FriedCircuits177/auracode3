#pragma once

#include <cstdlib>

#include "auralib/hardware_config.h"

// Claw control helpers. Positive power closes, negative power opens.

struct Claw {
    void stop() const {
        claw_motor.move(0);
    }

    void open(int power = -127) const {
        claw_motor.move(-std::abs(power));
    }

    void close(int power = 127) const {
        claw_motor.move(std::abs(power));
    }
};

inline Claw claw;
