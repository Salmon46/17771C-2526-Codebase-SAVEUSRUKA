#include "control/chassis_controller.hpp"
#include "control/mpc_runner.hpp" // To stop the path tracker on a mode change
#include "hal/globals.hpp"
#include <algorithm>

namespace control {

ChassisController chassis_control;

ChassisController::ChassisController() : current_mode(DriveMode::TELEOP_VOLTAGE) {}

void ChassisController::setMode(DriveMode mode) {
    if (mode == DriveMode::TELEOP_VOLTAGE && current_mode == DriveMode::AUTON_MPC_ADRC) {
        // If we were running MPC and we switch to teleop, we need to kill the MPC task
        stopPath(); 
    }
    current_mode = mode;
}

DriveMode ChassisController::getMode() const {
    return current_mode;
}

void ChassisController::moveVoltage(int left_mv, int right_mv) {
    if (current_mode == DriveMode::TELEOP_VOLTAGE) {
        // Bound to V5 maximums
        left_mv = std::max(-12000, std::min(12000, left_mv));
        right_mv = std::max(-12000, std::min(12000, right_mv));

        hal::left_drive.move_voltage(left_mv);
        hal::right_drive.move_voltage(right_mv);
    }
}

void ChassisController::update() {
    // Left intentionally blank for now. 
    // The MPC task handles its own ADRC update loops asynchronously. 
    // If further inner loop things are needed for teleop, they go here.
}

} // namespace control
