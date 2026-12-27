#pragma once
#include <atomic>
#include "lemlib/chassis/chassis.hpp"

// Toggle MCL Failsafe. Setting this to 0 instantly defaults the entire robot exclusively to Lemlib Odometry.
#define ENABLE_MCL 1 

#if ENABLE_MCL
#include "estimation/mcl_core.hpp"
#endif

namespace estimation {

// Track if the IMU is currently performing its self-calibration
extern std::atomic<bool> is_calibrating;

// Expose the LemLib chassis for movement commands that don't need MPC
extern lemlib::Chassis locator;

#if ENABLE_MCL
// Expose the new ParticleFilter
extern mcl_core::ParticleFilter mcl;
#endif

// Uniform method to fetch the system's best pose estimate, resolving whether MCL is enabled or not
lemlib::Pose getRobotPose();

// Force sets the global position of the robot (used for Auton initiation)
void setRobotPose(float x, float y, float theta_deg);

// Must be called in initialize() to configure and start the trackers
void init();

} // namespace estimation
