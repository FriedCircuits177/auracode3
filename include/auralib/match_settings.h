#pragma once
#include "auralib/definitions.h"
#include "auralib/routines.h"

// * The following are to be changed before each match. *

inline int active_field = 1;
inline AllianceColour active_colour = AllianceColour::Red;

inline void selected_routine(){
    soloAWP(autonomousData);
}
