#include "main.h"
#include "app/ui.hpp"
#include "control/chassis_controller.hpp"
#include "estimation/localization.hpp"
#include "subsystems/intake.hpp"
#include "subsystems/pneumatics.hpp"
#include "control/adrc.hpp"
#include "control/mpc_runner.hpp"
#include "hal/globals.hpp"

// Background task to run subsystem state machines
void subsystemLoop(void *param) {
  uint32_t now = pros::millis();
  uint32_t last_mcl_print = 0;
  while (true) {
    subsystem::intake.update();
    control::chassis_control.update();
    app::ui::update();

    if (pros::millis() - last_mcl_print >= 250) {
      lemlib::Pose pose = estimation::getRobotPose();
      // std::printf("[MCL] x=%.2f y=%.2f th=%.2f\n", pose.x, pose.y, pose.theta);
      last_mcl_print = pros::millis();
    }

    pros::Task::delay_until(&now, 20);
  }
}

namespace {
pros::Task* subsystem_task = nullptr;
} // namespace

void initialize() {
  // Set drivetrain to brake hold
  hal::left_drive.set_brake_mode_all(pros::MotorBrake::hold);
  hal::right_drive.set_brake_mode_all(pros::MotorBrake::hold);

  // Start Custom UI
  app::ui::init();

  // Start Layers
  estimation::init(); // Starts LemLib odometry and MCL particle filter
  if (subsystem_task == nullptr) {
    subsystem_task = new pros::Task(
        subsystemLoop,
        nullptr,
        TASK_PRIORITY_DEFAULT,
        8192,
        "Subsystem Loop");
  }
}

void disabled() {
  control::stopPath();
  control::stop_adrc_task();
  control::chassis_control.setMode(control::DriveMode::TELEOP_VOLTAGE);
}

void competition_initialize() {}

void autonomous() {
  app::ui::run_auton();
}

void opcontrol() {
  control::stopPath();
  control::stop_adrc_task();

  pros::Controller master(pros::E_CONTROLLER_MASTER);

  // Ensure we are in teleop mode
  control::chassis_control.setMode(control::DriveMode::TELEOP_VOLTAGE);

  // Initial Subsystem States
  subsystem::intake.setState(subsystem::IntakeState::IDLE);
  bool intake_holding = false;

  uint32_t now = pros::millis();
  while (true) {
    // --- Drive Control ---
    // Tank drive
    int left_y = master.get_analog(ANALOG_LEFT_Y);
    int right_y = master.get_analog(ANALOG_RIGHT_Y);

    int left_mv = left_y * (12000 / 127);
    int right_mv = right_y * (12000 / 127);

    control::chassis_control.moveVoltage(left_mv, right_mv);

    // --- Subsystem Control ---

    // Intake (R1/R2)
    // 1. Handle toggles independently
    if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_L1)) {
      intake_holding = !intake_holding;
    }

    // 2. Evaluate state based on input priority
    if (master.get_digital(DIGITAL_R1)) {
      subsystem::intake.setState(subsystem::IntakeState::SCORING);
    } else if (master.get_digital(DIGITAL_R2)) {
      subsystem::intake.setState(subsystem::IntakeState::REVERSING);
    } else if (master.get_digital(DIGITAL_Y)) {
      subsystem::intake.setState(subsystem::IntakeState::MIDDLESCORING);
    }else {
      subsystem::intake.setState(intake_holding
                                     ? subsystem::IntakeState::HOLDING
                                     : subsystem::IntakeState::IDLE);
    }

    // Pneumatics
    if (master.get_digital_new_press(DIGITAL_UP)) {
      subsystem::descore.toggle();
    }
    if (master.get_digital_new_press(DIGITAL_L2)) {
      subsystem::wing.toggle();
    }
    if (master.get_digital_new_press(DIGITAL_B)) {
      subsystem::tongue.toggle();
    }

    pros::Task::delay_until(&now, 20);
  }
}
