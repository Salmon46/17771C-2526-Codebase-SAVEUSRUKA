#include "hal/globals.hpp"
#include "hal/ports.hpp"

namespace hal {

// --- Drivetrain ---
pros::MotorGroup left_drive({LEFT_DRIVE_1, LEFT_DRIVE_2, LEFT_DRIVE_3});
pros::MotorGroup right_drive({RIGHT_DRIVE_1, RIGHT_DRIVE_2, RIGHT_DRIVE_3});

// --- Subsystems ---
// Using 600 RPM gearset for intakes as standard, change if different
pros::Motor first_stage(FIRST_STAGE_PORT, pros::v5::MotorGears::blue);
pros::Motor back_stage(BACK_STAGE_PORT, pros::v5::MotorGears::blue);

// Initialize pneumatics starting false (retracted)
pros::adi::Pneumatics wing_mech(WING_MECH_PORT, false);
pros::adi::Pneumatics middle_1mech(MIDDLE_1MECH_PORT, false);
pros::adi::Pneumatics middle_2mech(MIDDLE_2MECH_PORT, false);
pros::adi::Pneumatics tongue_mech(TONGUE_MECH_PORT, false);
pros::adi::Pneumatics middle_descore(MIDDLE_DESCORE_PORT, false);

// --- Sensors ---
pros::Imu imu(IMU_PORT);

// Rotation sensors for LemLib. 
pros::Rotation horizontal_encoder(
    (HORIZONTAL_ENCODER_PORT < 0) ? -HORIZONTAL_ENCODER_PORT : HORIZONTAL_ENCODER_PORT
);
// Reversing handled separately if constructor doesn't take bool
struct RotationReverser {
    RotationReverser() {
        if (HORIZONTAL_ENCODER_PORT < 0) horizontal_encoder.set_reversed(true);
    }
} h_reverser;

pros::Rotation vertical_encoder(
    (VERTICAL_ENCODER_PORT < 0) ? -VERTICAL_ENCODER_PORT : VERTICAL_ENCODER_PORT
);
struct VRotationReverser {
    VRotationReverser() {
        if (VERTICAL_ENCODER_PORT < 0) vertical_encoder.set_reversed(true);
    }
} v_reverser;

// Distance sensors for MCL
/*pros::Distance dist_front(DIST_FRONT_PORT);
pros::Distance dist_right(DIST_RIGHT_PORT);
pros::Distance dist_left(DIST_LEFT_PORT);
pros::Distance dist_back(DIST_BACK_PORT);*/

} // namespace hal
