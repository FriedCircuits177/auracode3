#pragma once
#include "lemlib/api.hpp"
#include "lemlib/chassis/chassis.hpp"
#include "lemlib/chassis/trackingWheel.hpp"
#include "main.h"
#include "pros/misc.hpp"
#include "pros/motor_group.hpp"
#include "pros/rotation.hpp"
#include "auralib/pid/pid.h"
#include "auralib/lift.h"
#include "auralib/claw.h"
// * The following are to be tuned according to hardware. *

// V5 Smart Ports (Motors/Sensors):
#define LEFT_DRIVETRAIN_FRONT 1
#define LEFT_DRIVETRAIN_BACK 2
#define RIGHT_DRIVETRAIN_FRONT 3
#define RIGHT_DRIVETRAIN_BACK 4

#define LEFT_CASCADE 5
#define RIGHT_CASCADE 6

#define CLAW 7
#define ACTIVE_TOGGLE 8

#define CLAW_DISTANCE_SENSOR 10

#define HORIZONTAL_ENCODER 11
#define VERTICAL_ENCODER 12
#define IMU_PORT 13

// 3-wire ADI ports (pneumatics)

#define PASSIVE_TOGGLE 'A'
#define TRAILER 'B'


// * The following are practical definitions of the hardware objects and need not be touched. *

inline pros::Controller master(pros::E_CONTROLLER_MASTER);

inline pros::MotorGroup left_motors({LEFT_DRIVETRAIN_FRONT,LEFT_DRIVETRAIN_BACK});
inline pros::MotorGroup right_motors({RIGHT_DRIVETRAIN_FRONT,RIGHT_DRIVETRAIN_BACK});

inline pros::MotorGroup cascade_motors({LEFT_CASCADE,-RIGHT_CASCADE});
inline pros::Motor active_toggle_motor(ACTIVE_TOGGLE);

inline pros::Motor claw_motor(CLAW);

inline pros::adi::DigitalOut passive_toggle_piston(PASSIVE_TOGGLE);
inline pros::adi::DigitalOut trailer_piston(TRAILER);

inline pros::IMU imu(IMU_PORT);
inline pros::Rotation horizontal_encoder (HORIZONTAL_ENCODER);
inline pros::Rotation vertical_encoder (VERTICAL_ENCODER);

inline lemlib::Drivetrain chassis(&left_motors,&right_motors,11.220,lemlib::Omniwheel::NEW_325,360,2);
inline lemlib::TrackingWheel horizontal_tracking_wheel (&horizontal_encoder,lemlib::Omniwheel::NEW_2 ,0);
inline lemlib::TrackingWheel vertical_tracking_wheel (&vertical_encoder,lemlib::Omniwheel::NEW_2 ,0);

inline lemlib::OdomSensors sensors(&vertical_tracking_wheel, nullptr, &horizontal_tracking_wheel, nullptr, &imu);

// lateral PID controller
inline lemlib::ControllerSettings lateral_controller(10, // proportional gain (kP)
                                              0, // integral gain (kI)
                                              0, // derivative gain (kD)
                                              0, // anti windup
                                              0, // small error range, in inches
                                              0, // small error range timeout, in milliseconds
                                              0, // large error range, in inches
                                              0, // large error range timeout, in milliseconds
                                              0 // maximum acceleration (slew)
);

// angular PID controller
inline lemlib::ControllerSettings angular_controller(2, // proportional gain (kP)
                                              0, // integral gain (kI)
                                              0, // derivative gain (kD)
                                              0, // anti windup
                                              0, // small error range, in degrees
                                              0, // small error range timeout, in milliseconds
                                              0, // large error range, in degrees
                                              0, // large error range timeout, in milliseconds
                                              0 // maximum acceleration (slew)
);

inline lemlib::Chassis base(chassis,lateral_controller,angular_controller,sensors);

inline auralib::PidConfig cascade_config{
    .kP = 1.0, .kI = 0.0, .kD = 0.0,
    .integralLimit = 0.0,
    .outputMin = -127.0, .outputMax = 127.0,
    .derivativeFilter = 0.0,
    .deadband = 0.0,
    .tolerance = 1.0, .settleTime = 100,
    .period = 10,
};

inline auralib::PidController cascade_pid(
    cascade_config,
    [] { return cascade_motors.get_position(); },
    [](double out) { cascade_motors.move_voltage(out * 12000.0 / 127.0); },
    "CascadePID");

inline Lift lift(cascade_pid, [] { cascade_motors.tare_position_all(); });

inline Claw claw;
