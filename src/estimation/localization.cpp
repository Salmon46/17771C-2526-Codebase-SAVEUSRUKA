#include "estimation/localization.hpp"
#include "hal/globals.hpp"
#include "hal/ports.hpp"
#include <atomic>
// Include our voxel likelihood 3D grid
#include "estimation/mcl_voxel_map.h"

#include "pros/rtos.hpp"

namespace estimation {
std::atomic<bool> is_calibrating{false};

// --- Lemlib Tracking Wheels Definition ---
lemlib::TrackingWheel horizontal_tracking_wheel(&hal::horizontal_encoder,
                                                hal::TRACKING_WHEEL_DIAMETER,
                                                hal::HORIZONTAL_OFFSET);

lemlib::TrackingWheel vertical_tracking_wheel(&hal::vertical_encoder,
                                              hal::TRACKING_WHEEL_DIAMETER,
                                              hal::VERTICAL_OFFSET);

// --- Bundling Sensors ---
lemlib::OdomSensors sensors(&vertical_tracking_wheel,   // vertical1
                            nullptr,                    // vertical2
                            &horizontal_tracking_wheel, // horizontal1
                            nullptr,                    // horizontal2
                            &hal::imu                   // IMU
);

// --- Lemlib Drivetrain Definition ---
lemlib::Drivetrain drivetrain(&hal::left_drive, &hal::right_drive,
                              hal::TRACK_WIDTH_IN, hal::WHEEL_DIAMETER,
                              hal::DRIVE_RPM,
                              8 // horizontal drift value
);

// Dummy controllers for tracking
lemlib::ControllerSettings linearController(10, 0, 3, 3, 1, 100, 3, 500, 5);
lemlib::ControllerSettings angularController(2, 0, 10, 3, 1, 100, 3, 500, 0);

lemlib::Chassis locator(drivetrain, linearController, angularController,
                        sensors);

#if ENABLE_MCL
/*
 * SensorConfig Reference:
 * The robot's tracking center is (0, 0, 0).
 * - offset.x: Lateral distance (inches) -> Positive is right of center.
 * - offset.y: Forward distance (inches) -> Positive is in front of center.
 * - offset.z: Height (inches) -> Positive is up from the floor.
 * - yaw: Bearing relative to Forward (0 deg). -> 90 = Right, 180 = Back, -90 =
 * Left.
 * - pitch: Up/Down tilt (0 deg is parallel to the floor). -> Positive tilts
 * upwards.
 */
mcl_core::ParticleFilter
    mcl({{hal::DIST_FRONT_PORT, {0.75f, 5.4f, 11.3f}, 0.0f, 0.0f},
         {hal::DIST_RIGHT_PORT, {5.95f, -3.15f, 8.0f}, 90.0f, 0.0f},
         {hal::DIST_LEFT_PORT, {-6.75f, -3.15f, 8.0f}, -90.0f, 0.0f},
         {hal::DIST_BACK_PORT, {-0.75f, -3.25f, 7.25f}, 180.0f, 0.0f}});

// MCL Background Task reference
pros::Task *mcl_task = nullptr;

// Odometry pose at the last filter step. The mutex keeps a pose reset from landing
// in the middle of a step.
static lemlib::Pose last_odom(0, 0, 0);
static pros::Mutex odom_mutex;

void mcl_loop() {
  uint32_t now = pros::millis();

  while (true) {
    if (mcl.isInitialized()) {
      odom_mutex.take();
      lemlib::Pose current_odom = locator.getPose();

      float global_dx = current_odom.x - last_odom.x;
      float global_dy = current_odom.y - last_odom.y;
      float dtheta = current_odom.theta - last_odom.theta;

      // Normalize dtheta to roughly -180 to 180 to avoid large wraps
      while (dtheta > 180.0f)
        dtheta -= 360.0f;
      while (dtheta < -180.0f)
        dtheta += 360.0f;

      // Convert global translation into local chassis translation
      // cw_zero_forward transformation:
      float rad = last_odom.theta * (M_PI / 180.0f);
      float s = std::sin(rad);
      float c = std::cos(rad);

      // Inverting X_global = local_x * c + local_y * s yields:
      float local_dx = c * global_dx - s * global_dy;
      float local_dy = s * global_dx + c * global_dy;

      // Predict Step
      mcl.predict(local_dx, local_dy, dtheta);
      last_odom = current_odom;
      odom_mutex.give();

      // Update Step - passes the voxel map pointer
      mcl.update(MAP_VOXEL_FIELD, MCL_MAP_DIM_X, MCL_MAP_DIM_Y, MCL_MAP_DIM_Z);

      // Resample
      mcl.resample();
    }
    pros::Task::delay_until(&now, 20); // 50 Hz
  }
}
#endif

lemlib::Pose getRobotPose() {
#if ENABLE_MCL
  if (mcl.isInitialized())
    return mcl.getFusedPose();
  return locator.getPose();
#else
  return locator.getPose();
#endif
}

void setRobotPose(float x, float y, float theta_deg) {
#if ENABLE_MCL
  odom_mutex.take();
  locator.setPose(x, y, theta_deg, false);
  last_odom = lemlib::Pose(x, y, theta_deg);
  mcl.init(x, y, theta_deg);
  odom_mutex.give();
#else
  locator.setPose(x, y, theta_deg, false);
#endif
}

void init() {
  is_calibrating = true;
  locator.calibrate();
  is_calibrating = false;

#if ENABLE_MCL
  mcl_task = new pros::Task(mcl_loop, "MCL Filter Task");
#endif
}

} // namespace estimation
