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

void initialize() {
    imu.reset(true);
    while (imu.is_calibrating()) {}

    initialise_field_values();
    init_auton_data();
    initialise_motor_brake_modes();

    cascade_pid.start();
}

void disabled() {}

void competition_initialize() {}

void autonomous() {
    selected_routine();
}

void opcontrol() {
    driver();
}
