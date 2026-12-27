#include "app/ui.hpp"
#include "app/autonomous.hpp"
#include "estimation/localization.hpp"
#include "hal/globals.hpp"
#include "hal/ports.hpp"
#include "robodash/api.h"
#include <cstdio>

namespace estimation {
extern std::atomic<bool> is_calibrating;
}
namespace control {
extern char mpc_status[64];
extern const char *solver_status_msg;
} // namespace control
namespace app {
extern char auton_runner_status[64];
}

namespace app {
namespace ui {

rd::Selector *auton_selector = nullptr;
rd::Console *telemetry_console = nullptr;

void init() {
  auton_selector =
      new rd::Selector({{"Red Left", &app::auton_match_red_left},
                        {"Red Right", &app::auton_match_red_right},
                        {"Blue Left", &app::auton_match_blue_left},
                        {"Blue Right", &app::auton_match_blue_right},
                        {"Skills", &app::auton_skills},
                        {"Tune ADRC Only", &app::auton_tune_adrc_only},
                        {"Tune MPC Only", &app::auton_tune_mpc_only},
                        {"Check MCL", &app::auton_mcl_check}});

  telemetry_console = new rd::Console("Telemetry");
}

void update() {
  if (!telemetry_console)
    return;

  // Rate limit to reduce screen flicker
  static uint32_t last_update = 0;
  if (pros::millis() - last_update < 100)
    return;
  last_update = pros::millis();

  // Clear console to avoid text overflow
  telemetry_console->clear();

  // Raw IMU Theta
  telemetry_console->println("--- IMU ---");
  telemetry_console->printf("Raw Th: %.2f deg\n", hal::imu.get_heading());
  telemetry_console->printf("Calib: %s\n",
                            estimation::is_calibrating ? "YES" : "DONE");

  // MCL Pose
  lemlib::Pose current_pose = estimation::getRobotPose();
  telemetry_console->println("--- MCL Odometry ---");
  telemetry_console->printf("X: %.2f in\n", current_pose.x);
  telemetry_console->printf("Y: %.2f in\n", current_pose.y);
  telemetry_console->printf("Th: %.2f deg\n\n", current_pose.theta);

  // Autonomous / MPC Status
  telemetry_console->println("--- Auton Status ---");
  telemetry_console->printf("Stage: %s\n", auton_runner_status);
  telemetry_console->printf("MPC: %s (%s)\n", control::mpc_status,
                            control::solver_status_msg);

  pros::Distance d_front(hal::DIST_FRONT_PORT);
  pros::Distance d_right(hal::DIST_RIGHT_PORT);
  pros::Distance d_left(hal::DIST_LEFT_PORT);
  pros::Distance d_back(hal::DIST_BACK_PORT);

  telemetry_console->printf("Left Dist: %d mm\n", d_left.get());
  telemetry_console->printf("Right Dist: %d mm\n", d_right.get());
  telemetry_console->printf("Back Dist: %d mm\n", d_back.get());
  telemetry_console->printf("Front Dist: %d mm\n", d_front.get());

  // Raw IMU Theta
  telemetry_console->println("--- IMU ---");
  telemetry_console->printf("Raw Th: %.2f deg\n", hal::imu.get_heading());
}

void run_auton() {
  if (!auton_selector) {
    return;
  }

  auto selected = auton_selector->get_auton();
  if (!selected.has_value()) {
    return;
  }

  selected->action();
}

} // namespace ui
} // namespace app
