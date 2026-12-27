#include "control/adrc.hpp"
#include "control/tunables.hpp"
#include "hal/globals.hpp"
#include "hal/ports.hpp"
#include "pros/rtos.hpp"
#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <iostream>

namespace control {

WheelADRC::WheelADRC(double b0, double w_c, double w_o)
    : b0(b0), w_c(w_c), w_o(w_o), z1(0), z2(0), u_prev(0), last_target(0),
      last_actual(0) {}

double WheelADRC::update(double target_rpm, double current_rpm, double dt) {
  last_target = target_rpm;
  last_actual = current_rpm;
  double beta1 = 2.0 * w_o;
  double beta2 = w_o * w_o;

  // 1. ESO Update (Euler integration)
  double e_eso = z1 - current_rpm;
  double z1_dot = z2 + b0 * u_prev - beta1 * e_eso;
  double z2_dot = -beta2 * e_eso;

  z1 += z1_dot * dt;
  z2 += z2_dot * dt;

  // 2. Control Law
  double u0 = w_c * (target_rpm - z1);
  double u = (u0 - z2) / b0;

  // Save for next iteration (MUST clamp to actual physical limits for ESO
  // stability)
  u_prev = std::max(-12000.0, std::min(12000.0, u));

  return u;
}

void WheelADRC::reset() {
  z1 = 0;
  z2 = 0;
  u_prev = 0;
  last_target = 0;
  last_actual = 0;
}

ADRCLogData WheelADRC::get_log_data() const {
  return {z1, z2, u_prev, last_target, last_actual};
}

// ---------------------------------------------------------
// Global ADRC Task Management
// ---------------------------------------------------------

static std::atomic<bool> adrc_running{false};
static std::atomic<bool> adrc_task_done{true};
static std::atomic<double> target_v_left{0.0};
static std::atomic<double> target_v_right{0.0};
static pros::Task *adrc_task_ptr = nullptr;

static WheelADRC *left_adrc_ptr = nullptr;
static WheelADRC *right_adrc_ptr = nullptr;

static double motorRpmToVelocity(double rpm) {
  return (rpm / hal::GEAR_RATIO) * (M_PI * hal::WHEEL_DIAMETER) / 60.0;
}

static void adrcTaskFn(void *param) {
  adrc_task_done = false;
  WheelADRC left_adrc(tunables::adrc_b0, tunables::adrc_w_c,
                      tunables::adrc_w_o);
  WheelADRC right_adrc(tunables::adrc_b0, tunables::adrc_w_c,
                       tunables::adrc_w_o);
  left_adrc_ptr = &left_adrc;
  right_adrc_ptr = &right_adrc;
  std::printf("[ADRC] Task Started\n");

  uint32_t now = pros::millis();
  constexpr double ADRC_DT = 0.01; // 100Hz = 10ms

  double v_left_history[3] = {0, 0, 0};
  double v_right_history[3] = {0, 0, 0};
  int filter_idx = 0;

  auto get_median = [](double *samples) {
    double temp[3] = {samples[0], samples[1], samples[2]};
    std::sort(temp, temp + 3);
    return temp[1];
  };

  while (adrc_running) {
    double v_left_cmd = target_v_left.load();
    double v_right_cmd = target_v_right.load();

    double rpm_left = hal::left_drive.get_actual_velocity();
    double rpm_right = hal::right_drive.get_actual_velocity();

    // Filter out encoder spikes
    v_left_history[filter_idx] = motorRpmToVelocity(rpm_left);
    v_right_history[filter_idx] = motorRpmToVelocity(rpm_right);
    filter_idx = (filter_idx + 1) % 3;

    double v_left_actual = get_median(v_left_history);
    double v_right_actual = get_median(v_right_history);

    int mv_left = left_adrc.update(v_left_cmd, v_left_actual, ADRC_DT);
    int mv_right = right_adrc.update(v_right_cmd, v_right_actual, ADRC_DT);

    hal::left_drive.move_voltage(std::max(-12000, std::min(12000, mv_left)));
    hal::right_drive.move_voltage(std::max(-12000, std::min(12000, mv_right)));

    pros::Task::delay_until(&now, 10);
  }

  hal::left_drive.move_voltage(0);
  hal::right_drive.move_voltage(0);
  left_adrc_ptr = nullptr;
  right_adrc_ptr = nullptr;
  adrc_task_done = true;
  std::printf("[ADRC] Task Finished\n");
}

ADRCLogData get_left_adrc_log() {
  if (left_adrc_ptr)
    return left_adrc_ptr->get_log_data();
  return {0, 0, 0, 0, 0};
}

ADRCLogData get_right_adrc_log() {
  if (right_adrc_ptr)
    return right_adrc_ptr->get_log_data();
  return {0, 0, 0, 0, 0};
}

void start_adrc_task() {
  if (adrc_running)
    return;
  if (adrc_task_ptr != nullptr) {
    delete adrc_task_ptr;
    adrc_task_ptr = nullptr;
  }
  target_v_left.store(0.0);
  target_v_right.store(0.0);
  adrc_running = true;
  adrc_task_done = false;
  adrc_task_ptr = new pros::Task(adrcTaskFn, nullptr, TASK_PRIORITY_DEFAULT + 1,
                                 8192, "ADRC Runner");
}

void stop_adrc_task() {
  adrc_running = false;
  uint32_t now = pros::millis();
  while (!adrc_task_done.load()) {
    pros::Task::delay_until(&now, 10);
  }
  if (adrc_task_ptr != nullptr) {
    delete adrc_task_ptr;
    adrc_task_ptr = nullptr;
  }
}

void set_adrc_targets(double v_left_cmd, double v_right_cmd) {
  target_v_left.store(v_left_cmd);
  target_v_right.store(v_right_cmd);
}

} // namespace control