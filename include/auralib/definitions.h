#pragma once
#include "lemlib/api.hpp"
#include <vector>
#include "main.h"

enum class AllianceColour {
    Red,
    Blue
};

struct Field {
    double red_near;
    double red_far;
    double blue_near;
    double blue_far;
};

struct AutonRoutineData{
    AllianceColour alliance_colour;
    double near_offset;
    double far_offset;
};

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

inline std::vector<Field> fields;
inline AutonRoutineData autonomousData;
