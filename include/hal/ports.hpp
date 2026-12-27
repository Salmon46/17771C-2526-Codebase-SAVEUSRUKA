#pragma once
// ─── Physical Port Definitions ───────────────────────────────────────
// Change these constants when swapping hardware; nothing else needs to change.

namespace hal {

// Use this for a sensor or piston that is not plugged in.
constexpr int NOT_CONNECTED = 0;

// --- Drivetrain Motors (negative = reversed) ---
constexpr int LEFT_DRIVE_1 = -19;
constexpr int LEFT_DRIVE_2 =-12;
constexpr int LEFT_DRIVE_3 = -13;

constexpr int RIGHT_DRIVE_1 = 10;
constexpr int RIGHT_DRIVE_2 = 9;
constexpr int RIGHT_DRIVE_3 = 8;

// --- Subsystem Motors ---
constexpr int FIRST_STAGE_PORT = 20;
constexpr int BACK_STAGE_PORT = 11;

// --- Sensors ---
constexpr int IMU_PORT = 4;
constexpr int HORIZONTAL_ENCODER_PORT = 7;
constexpr int VERTICAL_ENCODER_PORT = -6; // negative = reversed

// --- Pneumatic ADI Ports ---
constexpr char WING_MECH_PORT = 'e';
constexpr char MIDDLE_1MECH_PORT = 'g';
constexpr char MIDDLE_2MECH_PORT = 'f';
constexpr char TONGUE_MECH_PORT = 'h';
constexpr char MIDDLE_DESCORE_PORT = NOT_CONNECTED;

// --- Distance Sensor Ports (for 3D Voxel MCL) ---
// Order matches MCL distance sensor mounting offsets: [0]=front, [1]=right, [2]=left, [3]=back
constexpr int DIST_FRONT_PORT = NOT_CONNECTED;
constexpr int DIST_RIGHT_PORT = 15;
constexpr int DIST_LEFT_PORT = 16;
constexpr int DIST_BACK_PORT = NOT_CONNECTED;

// --- Port Checks ---
template <int N>
constexpr bool portsAreValid(const int (&ports)[N], int max) {
    for (int i = 0; i < N; i++) {
        int port = ports[i] < 0 ? -ports[i] : ports[i];
        if (port == NOT_CONNECTED) continue;
        if (port > max) return false;
        for (int j = 0; j < i; j++) {
            if (port == (ports[j] < 0 ? -ports[j] : ports[j])) return false;
        }
    }
    return true;
}

constexpr int SMART_PORTS[] = {
    LEFT_DRIVE_1, LEFT_DRIVE_2, LEFT_DRIVE_3, RIGHT_DRIVE_1, RIGHT_DRIVE_2, RIGHT_DRIVE_3,
    FIRST_STAGE_PORT, BACK_STAGE_PORT, IMU_PORT, HORIZONTAL_ENCODER_PORT, VERTICAL_ENCODER_PORT,
    DIST_FRONT_PORT, DIST_RIGHT_PORT, DIST_LEFT_PORT, DIST_BACK_PORT};
static_assert(portsAreValid(SMART_PORTS, 21), "A smart port is used twice or is above 21");

constexpr int adiNumber(char port) { return port == NOT_CONNECTED ? 0 : port - 'a' + 1; }
constexpr int ADI_PORTS[] = {adiNumber(WING_MECH_PORT), adiNumber(MIDDLE_1MECH_PORT),
                             adiNumber(MIDDLE_2MECH_PORT), adiNumber(TONGUE_MECH_PORT),
                             adiNumber(MIDDLE_DESCORE_PORT)};
static_assert(portsAreValid(ADI_PORTS, 8), "A pneumatic port is used twice or is not a-h");

// --- Drivetrain Physical Constants ---
constexpr double TRACK_WIDTH_IN = 13.5;
constexpr double WHEEL_DIAMETER = 2.75; // inches (omniwheel)
constexpr double DRIVE_RPM = 450;       // Final wheel RPM after gearing
constexpr double GEAR_RATIO =
    1.3333333333333333; // external gear ratio (motor RPM / wheel RPM)

// --- Tracking Wheel Constants ---
constexpr double TRACKING_WHEEL_DIAMETER = 2.75; // inches
constexpr double HORIZONTAL_OFFSET = -1.75;
constexpr double VERTICAL_OFFSET = 0.0;

} // namespace hal
