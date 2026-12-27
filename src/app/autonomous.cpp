#include "app/autonomous.hpp"
#include "app/auton_runner.hpp"
#include "control/adrc.hpp"
#include "control/chassis_controller.hpp"
#include "control/mpc_runner.hpp"
#include "estimation/localization.hpp"
#include "hal/globals.hpp"
#include "hal/ports.hpp"
#include "pros/rtos.hpp"
#include "subsystems/intake.hpp"
#include "subsystems/pneumatics.hpp"
#include <atomic>
#include <cmath>
#include <cstdio>
#include <vector>

namespace app {
namespace {
struct RoutineWorkerArgs {
  const char *manifest;
};

pros::Task *auton_worker_task = nullptr;
std::atomic<bool> auton_worker_done{true};

std::atomic<bool> telemetry_active{false};
pros::Task *telemetry_task = nullptr;

void telemetryWorker(void *ptr) {
  uint32_t start_time = pros::millis();
  while (telemetry_active) {
    uint32_t now = pros::millis();
    lemlib::Pose pose =
        estimation::locator
            .getPose(); // odometry only, without the particle filter

    control::ADRCLogData left = control::get_left_adrc_log();
    control::ADRCLogData right = control::get_right_adrc_log();

    // MPC status (simplified for now, could be expanded)
    // Format: DATA: time, x, y, th, l_target, l_act, l_z1, l_z2, l_u, r_target,
    // r_act, r_z1, r_z2, r_u
    printf("DATA: %d, %.2f, %.2f, %.2f, %.2f, %.2f, %.2f, %.2f, %.2f, %.2f, "
           "%.2f, %.2f, %.2f, %.2f\n",
           (int)(now - start_time), pose.x, pose.y, pose.theta, left.target,
           left.actual, left.z1, left.z2, left.u, right.target, right.actual,
           right.z1, right.z2, right.u);

    pros::delay(20); // 50Hz
  }
}

void start_telemetry() {
  telemetry_active = true;
  if (telemetry_task)
    delete telemetry_task;
  telemetry_task = new pros::Task(telemetryWorker, nullptr, "Telemetry");
  std::printf("[Telemetry] Started\n");
}

void stop_telemetry() {
  telemetry_active = false;
  pros::delay(50);
  if (telemetry_task) {
    delete telemetry_task;
    telemetry_task = nullptr;
  }
  std::printf("[Telemetry] Stopped\n");
}

std::atomic<bool> mpc_telemetry_active{false};
pros::Task *mpc_telemetry_task = nullptr;

void mpcTelemetryWorker(void *ptr) {
  uint32_t start_time = pros::millis();
  while (mpc_telemetry_active) {
    uint32_t now = pros::millis();
    MpcLogData log_data = control::get_mpc_log();

    // Format: time, a_x, a_y, a_th, t_x, t_y, t_th, cmd_v, cmd_w, ref_v, ref_w
    std::printf("MPC_DATA: %d, %.3f, %.3f, %.3f, %.3f, %.3f, %.3f, %.3f, %.3f, %.3f, %.3f\n",
           (int)(now - start_time), 
           log_data.actual_x, log_data.actual_y, log_data.actual_theta,
           log_data.target_x, log_data.target_y, log_data.target_theta,
           log_data.cmd_v, log_data.cmd_omega,
           log_data.target_v, log_data.target_omega);

    pros::delay(20); // 50Hz
  }
}

void start_mpc_telemetry() {
  mpc_telemetry_active = true;
  if (mpc_telemetry_task)
    delete mpc_telemetry_task;
  mpc_telemetry_task = new pros::Task(mpcTelemetryWorker, nullptr, "MPC Telemetry");
  std::printf("[MPC Telemetry] Started\n");
}

void stop_mpc_telemetry() {
  mpc_telemetry_active = false;
  pros::delay(50);
  if (mpc_telemetry_task) {
    delete mpc_telemetry_task;
    mpc_telemetry_task = nullptr;
  }
  std::printf("[MPC Telemetry] Stopped\n");
}

void autonRoutineWorker(void *raw) {
  RoutineWorkerArgs *args = static_cast<RoutineWorkerArgs *>(raw);
  if (!args) {
    auton_worker_done.store(true);
    return;
  }

  AutonRunner::executeRoutine(args->manifest);
  auton_worker_done.store(true);
  delete args;
}

void runRoutineWithWorker(const char *manifest) {
  if (auton_worker_task != nullptr) {
    delete auton_worker_task;
    auton_worker_task = nullptr;
  }

  auton_worker_done.store(false);
  RoutineWorkerArgs *args = new RoutineWorkerArgs{manifest};
  auton_worker_task = new pros::Task(
      autonRoutineWorker, args, TASK_PRIORITY_DEFAULT, 32768, "Auton Worker");

  while (!auton_worker_done.load()) {
    pros::delay(20);
  }

  if (auton_worker_task != nullptr) {
    delete auton_worker_task;
    auton_worker_task = nullptr;
  }
}
} // namespace

void auton_skills() {
  std::printf("[Auton] Starting Skills Routine\n");
  control::chassis_control.setMode(control::DriveMode::AUTON_MPC_ADRC);
  runRoutineWithWorker("99-skills/manifest.json");
  control::chassis_control.setMode(control::DriveMode::TELEOP_VOLTAGE);
}

void auton_match_red_left() {
  control::chassis_control.setMode(control::DriveMode::AUTON_MPC_ADRC);
  runRoutineWithWorker("match_red_left/manifest.json");
  control::chassis_control.setMode(control::DriveMode::TELEOP_VOLTAGE);
}

void auton_match_red_right() {
  control::chassis_control.setMode(control::DriveMode::AUTON_MPC_ADRC);
  runRoutineWithWorker("match_red_right/manifest.json");
  control::chassis_control.setMode(control::DriveMode::TELEOP_VOLTAGE);
}

void auton_match_blue_left() {
  control::chassis_control.setMode(control::DriveMode::AUTON_MPC_ADRC);
  runRoutineWithWorker("match_blue_left/manifest.json");
  control::chassis_control.setMode(control::DriveMode::TELEOP_VOLTAGE);
}

void auton_match_blue_right() {
  control::chassis_control.setMode(control::DriveMode::AUTON_MPC_ADRC);
  runRoutineWithWorker("match_blue_right/manifest.json");
  control::chassis_control.setMode(control::DriveMode::TELEOP_VOLTAGE);
}

void auton_tune_adrc_only() {
  control::start_adrc_task();
  start_telemetry();

  // Multi-step velocity test
  double steps[] = {20.0, 40.0, 60.0, 30.0,
                    0.0};
  for (double v : steps) {
    control::set_adrc_targets(v, v);
    pros::delay(200);
  }

  stop_telemetry();
  control::stop_adrc_task();
}

void auton_tune_mpc_only() {
  std::printf("[Auton] Starting tune-mpc Routine\n");
  start_mpc_telemetry();
  control::chassis_control.setMode(control::DriveMode::AUTON_MPC_ADRC);
  runRoutineWithWorker("tune-mpc/manifest.json");
  control::chassis_control.setMode(control::DriveMode::TELEOP_VOLTAGE);
  stop_mpc_telemetry();
}

void auton_mcl_check() {
  std::printf("[MCL Check] Starting Continuous MCL Diagnostic Routine\n");
  std::printf("!!! PLACE BOT AT (0, -48) FACING NORTH !!!\n");

  estimation::setRobotPose(0.0f, -48.0f, 0.0f);
  pros::delay(200);

  // Take over drivetrain manually utilizing the underlying ADRC velocity loops
  control::start_adrc_task();

  std::printf("================ MCL DIAGNOSTIC STREAM =================\n");
  std::printf("Copy the following MCL_DATA rows into a text file and run "
              "Utilities/MCL/visualize_mcl.py\n\n");

  uint32_t start_time = pros::millis();
  uint32_t elapsed = 0;

  // Run a 10.5 second pseudo-random path utilizing standard ADRC targets (in/s)
  while (elapsed < 10500) {
    elapsed = pros::millis() - start_time;

    // Movement Profile: Forward -> Stop -> Turn -> Stop -> Forward -> Back ->
    // Stop
    if (elapsed < 2000) {
      control::set_adrc_targets(15.0, 15.0); // Fwd 15 in/s
    } else if (elapsed < 3000) {
      control::set_adrc_targets(0.0, 0.0); // Stop to settle
    } else if (elapsed < 4200) {
      control::set_adrc_targets(10.0, -10.0); // Spin right
    } else if (elapsed < 5000) {
      control::set_adrc_targets(0.0, 0.0); // Stop
    } else if (elapsed < 7500) {
      control::set_adrc_targets(18.0, 18.0); // Drive fast
    } else if (elapsed < 9000) {
      control::set_adrc_targets(-12.0, -12.0); // Reverse
    } else {
      control::set_adrc_targets(0.0, 0.0); // Stop
    }

    lemlib::Pose odom = estimation::locator.getPose();
    lemlib::Pose mcl_pose = odom;
#if ENABLE_MCL
    mcl_pose = estimation::mcl.getFusedPose();
#endif

    // Format: time, o_x, o_y, o_th, m_x, m_y, m_th
    std::printf("MCL_DATA: %d, %.3f, %.3f, %.3f, %.3f, %.3f, %.3f\n",
                (int)elapsed, odom.x, odom.y, odom.theta, mcl_pose.x,
                mcl_pose.y, mcl_pose.theta);

    pros::delay(20); // 50Hz telemetry matching sensor loops
  }

  control::stop_adrc_task();
  std::printf(
      "\n================ END MCL DIAGNOSTIC STREAM =================\n");
}
} // namespace app
