#pragma once

namespace control {
namespace tunables {

// ============================================================================
// ADRC TUNING CONSTANTS
// ============================================================================
// Represents the natural acceleration of the physical robot system per unit of
// voltage. Needs to be found via system identification or trial and error.
constexpr double adrc_b0 = 0.02;

// Controller Bandwidth: How aggressively the motor tries to reach the target
// RPM.
constexpr double adrc_w_c = 10.0;

// Observer Bandwidth: How fast the ADRC state estimator identifies external
// disturbances. Rule of thumb: usually 3x to 5x of w_c.
constexpr double adrc_w_o = 30.0;

// Faster gains, only stable if both drive sides are balanced
/*
constexpr double adrc_b0 = 0.015;
constexpr double adrc_w_c = 40.0;
constexpr double adrc_w_o = 100.0;
*/

// ============================================================================
// MPC SOLVER WEIGHTS & LIMITS
// ============================================================================

// --- Q Matrix (State tracking Error) ---
constexpr double mpc_Q_x = 100.0;
constexpr double mpc_Q_y = 100.0;
constexpr double mpc_Q_theta = 50.0;
// v and w states are only actively tracked by Stack 6 (NMPC Full)
constexpr double mpc_Q_v = 0.0;
constexpr double mpc_Q_w = 0.0;

// --- R Matrix (Input Effort/Actuation limits) ---
constexpr double mpc_R_v = 0.01;
constexpr double mpc_R_w = 0.01;

// --- QN Matrix (Terminal State Error at the end of the horizon) ---
constexpr double mpc_QN_x = 100.0;
constexpr double mpc_QN_y = 100.0;
constexpr double mpc_QN_theta = 50.0;
// v and w are only actively capped by Stack 6
constexpr double mpc_QN_v = 0.0;
constexpr double mpc_QN_w = 0.0;

// --- Physical Limits (Used directly inside Stack 3 and 4) ---
constexpr double mpc_v_max = 60.0;
constexpr double mpc_w_max = 3.0;

} // namespace tunables
} // namespace control
