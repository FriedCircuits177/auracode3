//                                                                        ░██             ░██████
//                                                                        ░██            ░██   ░██
//  ░██████   ░██    ░██ ░██░████  ░██████    ░███████   ░███████   ░████████  ░███████        ░██
//       ░██  ░██    ░██ ░███           ░██  ░██    ░██ ░██    ░██ ░██    ░██ ░██    ░██   ░█████
//  ░███████  ░██    ░██ ░██       ░███████  ░██        ░██    ░██ ░██    ░██ ░█████████       ░██
// ░██   ░██  ░██   ░███ ░██      ░██   ░██  ░██    ░██ ░██    ░██ ░██   ░███ ░██        ░██   ░██
//  ░█████░██  ░█████░██ ░██       ░█████░██  ░███████   ░███████   ░█████░██  ░███████   ░██████
//
//

//import pros stuff
#include "lemlib/api.hpp"
#include "main.h"

//import auralib files
#include "auralib/driver.h"
#include "auralib/autonomous.h"
#include "auralib/match_settings.h"
#include "auralib/routines.h"
#include "auralib/definitions.h"
#include "auralib/match_setup.h"
#include "auralib/hardware_config.h"
#include "auralib/lift.h"

void initialize() {
    base.calibrate();
    while (imu.is_calibrating()) {pros::delay(10);}
    initialise_field_values();
    init_auton_data();
    initialise_motor_brake_modes();

    lift.zero();          // cascade is guaranteed fully down here
    lift.start();
    trailer_piston.set_value(false); //trailer defaults to UP (piston retracted)
    passive_toggle_piston.set_value(false); //toggle piston defaults to RETRACTED, wings default UP, back toggle defaults UP
}

void disabled() {}

void competition_initialize() {}

void autonomous() {
    selected_routine();
}

void opcontrol() {
    driver();
}
