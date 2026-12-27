#pragma once

namespace control {

struct ADRCLogData {
    double z1;
    double z2;
    double u;
    double target;
    double actual;
};

class WheelADRC {
public:
    WheelADRC(double b0, double w_c, double w_o);

    // Call this every dt (e.g., 0.01s)
    // Returns the voltage command (in millivolts, to be constrained -12000 to +12000)
    double update(double target_rpm, double current_rpm, double dt);

    void reset();

    ADRCLogData get_log_data() const;

    // Tuning parameters if needed live
    double b0;
    double w_c;
    double w_o;

private:
    // ESO state
    double z1;
    double z2;

    double u_prev;

    // Latest data for telemetry
    double last_target;
    double last_actual;
};

// Global task management for the decoupled 100Hz ADRC
void start_adrc_task();
void stop_adrc_task();
void set_adrc_targets(double v_left_cmd, double v_right_cmd);

// Telemetry getters
ADRCLogData get_left_adrc_log();
ADRCLogData get_right_adrc_log();

} // namespace control
