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

inline std::vector<Field> fields;
inline AutonRoutineData autonomousData;
