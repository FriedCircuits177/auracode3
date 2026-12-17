#include "lemlib/api.hpp"
#include "auralib/driver.h"
#include "auralib/hardware_config.h"
#include "auralib/claw.h"
#include "main.h"
#include "pros/misc.h"

void driver() {
    // Hold the cascade at its current height until manual control is used.
    cascade_pid.setTarget(cascade_motors.get_position());

    bool cascade_manual = false;
    bool r2_prev = false;
    bool r2_timer_active = false;
    uint32_t r2_release_time = 0;

    while (true) {
        // Tank drive
        const int left_y = master.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);
        const int right_y = master.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_Y);
        base.tank(left_y, right_y);

        // Cascade: L1 raises, L2 lowers, otherwise PID holds position
        const bool l1 = master.get_digital(pros::E_CONTROLLER_DIGITAL_L1);
        const bool l2 = master.get_digital(pros::E_CONTROLLER_DIGITAL_L2);

        const bool up = master.get_digital(pros::E_CONTROLLER_DIGITAL_UP);
        const bool down = master.get_digital(pros::E_CONTROLLER_DIGITAL_DOWN);
        if (l1) {
            cascade_pid.setEnabled(false);
            cascade_motors.move(127);
            cascade_manual = true;
        } else if (l2) {
            cascade_pid.setEnabled(false);
            cascade_motors.move(-127);
            cascade_manual = true;
        } else if (cascade_manual) {
            cascade_pid.setTarget(cascade_motors.get_position());
            cascade_pid.setEnabled(true);
            cascade_manual = false;
        }

        if (up){
            active_toggle_motor.move(127);
        } else if (down){
            active_toggle_motor.move(-127);
        }else{
            active_toggle_motor.move(0);
        }

        // Claw: R1 closes, R2 opens, otherwise stop
        const bool r1 = master.get_digital(pros::E_CONTROLLER_DIGITAL_R1);
        const bool r2 = master.get_digital(pros::E_CONTROLLER_DIGITAL_R2);

        if (r1) {
            claw.close(127);
        } else if (r2) {
            claw.open(127);
        } else {
            claw.stop();
        }

        // Non-blocking 1000ms timer after R2 is released -> cascade target 0
        if (r2) {
            r2_timer_active = false;
        } else {
            if (r2_prev) {
                r2_timer_active = true;
                r2_release_time = pros::millis();
            }
            if (r2_timer_active && (pros::millis() - r2_release_time >= 1000)) {
                cascade_pid.setTarget(0);
                r2_timer_active = false;
            }
        }
        r2_prev = r2;

        pros::delay(10);
    }
}
