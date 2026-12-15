#include "lemlib/api.hpp"
#include "auralib/autonomous.h"
#include "auralib/hardware_config.h"
#include "main.h"

void score_macro(LoadType load_type, int clawOpenDelay){
    lift.score(load_type,false);
    claw.open();
    pros::delay(clawOpenDelay);
}
