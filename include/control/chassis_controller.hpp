#pragma once

namespace control {

enum class DriveMode {
    TELEOP_VOLTAGE,
    AUTON_MPC_ADRC
};

class ChassisController {
public:
    ChassisController();

    void setMode(DriveMode mode);
    DriveMode getMode() const;

    // Direct voltage control (e.g. from joystick), requires TELEOP_VOLTAGE mode
    void moveVoltage(int left_mv, int right_mv);

    // Call periodically in a background task (e.g., every 20ms)
    // to keep ADRC updated, check state switches, etc.
    void update();

private:
    DriveMode current_mode;
};

extern ChassisController chassis_control;

} // namespace control
