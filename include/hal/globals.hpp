#pragma once
#include "pros/adi.hpp"
#include "pros/distance.hpp"
#include "pros/imu.hpp"
#include "pros/motor_group.hpp"
#include "pros/motors.hpp"
#include "pros/rotation.hpp"

namespace hal {

// --- Drivetrain ---
extern pros::MotorGroup left_drive;
extern pros::MotorGroup right_drive;

// --- Subsystems ---
extern pros::Motor first_stage;
extern pros::Motor back_stage;

extern pros::adi::Pneumatics wing_mech;
extern pros::adi::Pneumatics middle_1mech;
extern pros::adi::Pneumatics middle_2mech;
extern pros::adi::Pneumatics tongue_mech;
extern pros::adi::Pneumatics middle_descore;

// --- Sensors ---
extern pros::Imu imu;

// We use pros::Rotation for LemLib tracking wheels
extern pros::Rotation horizontal_encoder;
extern pros::Rotation vertical_encoder;

// Distance sensors for MCL
/*extern pros::Distance dist_front;
extern pros::Distance dist_right;
extern pros::Distance dist_left;
extern pros::Distance dist_back;*/

} // namespace hal