#pragma once

// ============================================================================
// LTV Unicycle Controller
// Ported from WPILib (allwpilib-2026.2.1) for use with the PROS RTOS.
//
// This controller uses a Linear Time-Varying (LTV) approach to compute
// optimal feedback gains via the Discrete Algebraic Riccati Equation (DARE).
// It linearizes the unicycle model at many velocities and stores the resulting
// LQR gain matrices in a lookup table for O(1) runtime evaluation.
//
// Units: inches, radians, seconds (matching project convention).
// ============================================================================

#include <cmath>
#include <cstdio>
#include <algorithm>
#include <map>

namespace control {

// ─── Lightweight Fixed-Size Matrix Math ──────────────────────────────────────
// Tiny matrix types for 3-state, 2-input systems.  No Eigen required.

struct Mat3x3 {
    double m[3][3];
    static Mat3x3 zero();
    static Mat3x3 identity();
};

struct Mat3x2 {
    double m[3][2];
    static Mat3x2 zero();
};

struct Mat2x3 {
    double m[2][3];
    static Mat2x3 zero();
};

struct Mat2x2 {
    double m[2][2];
    static Mat2x2 zero();
    static Mat2x2 identity();
};

struct Vec3 {
    double v[3];
};

struct Vec2 {
    double v[2];
};

// ─── Matrix operations ──────────────────────────────────────────────────────

Mat3x3 mul33_33(const Mat3x3& a, const Mat3x3& b);
Mat3x2 mul33_32(const Mat3x3& a, const Mat3x2& b);
Mat3x3 mul32_23(const Mat3x2& a, const Mat2x3& b);
Mat2x3 mul23_33(const Mat2x3& a, const Mat3x3& b);
Mat2x2 mul23_32(const Mat2x3& a, const Mat3x2& b);
Mat2x3 mul22_23(const Mat2x2& a, const Mat2x3& b);

Mat3x3 add33(const Mat3x3& a, const Mat3x3& b);
Mat3x3 sub33(const Mat3x3& a, const Mat3x3& b);
Mat2x2 add22(const Mat2x2& a, const Mat2x2& b);

Mat3x3 transpose33(const Mat3x3& a);
Mat2x3 transpose32(const Mat3x2& a);
Mat3x2 transpose23(const Mat2x3& a);

Vec2 mul23_v3(const Mat2x3& m, const Vec3& v);

double norm33(const Mat3x3& a);

// 3x3 LU solve: solve A*X = B where X and B are 3x3
Mat3x3 lu_solve33_33(const Mat3x3& A, const Mat3x3& B);
// 3x3 LU solve: solve A*X = B where X and B are 3x2
Mat3x2 lu_solve33_32(const Mat3x3& A, const Mat3x2& B);

// Cholesky decomposition of a 2x2 SPD matrix (lower triangular L, A = L*Lt)
Mat2x2 cholesky22(const Mat2x2& A);
// Solve L*L^T * X = B for X, where L is lower-triangular 2x2, X and B are 2x3
Mat2x3 cholesky_solve22_23(const Mat2x2& L, const Mat2x3& B);

// ─── Discretization ─────────────────────────────────────────────────────────
// Matrix exponential of the augmented [A B; 0 0] system for small 3x3+2 case.
// Uses scaling and squaring with a Taylor series on the 5x5 augmented matrix.
void discretizeAB(const Mat3x3& contA, const Mat3x2& contB, double dt,
                  Mat3x3& discA, Mat3x2& discB);

// ─── DARE Solver ─────────────────────────────────────────────────────────────
// Solves the Discrete Algebraic Riccati Equation using the SDA algorithm:
//   AᵀXA − X − AᵀXB(BᵀXB + R)⁻¹BᵀXA + Q = 0
// Returns the stabilizing solution X.
Mat3x3 solveDARE(const Mat3x3& A, const Mat3x2& B, const Mat3x3& Q,
                 const Mat2x2& R_chol);

// ─── Interpolating Gain Table ────────────────────────────────────────────────
// Stores K matrices indexed by velocity with linear interpolation.
class GainTable {
public:
    void insert(double velocity, const Mat2x3& K);
    Mat2x3 lookup(double velocity) const;
private:
    std::map<double, Mat2x3> table_;
};

// ─── LTV Unicycle Controller ─────────────────────────────────────────────────

struct LTVOutput {
    double v;      // linear velocity command  (in/s)
    double omega;  // angular velocity command (rad/s)
};

class LTVUnicycleController {
public:
    /**
     * Construct the controller. Precomputes the gain lookup table.
     *
     * @param Qelems  Maximum desired state error tolerances {x, y, heading}
     *                  x, y in inches; heading in radians.
     * @param Relems  Maximum desired control effort {v, omega}
     *                  v in in/s; omega in rad/s.
     * @param dt      Control loop period in seconds (e.g. 0.02).
     * @param maxVelocity  Max velocity for the gain table (in/s). Must be > 0.
     */
    LTVUnicycleController(const double Qelems[3], const double Relems[2],
                          double dt, double maxVelocity);

    /**
     * Calculate the controller output.
     *
     * @param cur_x, cur_y, cur_theta   Current robot pose (inches, radians).
     * @param ref_x, ref_y, ref_theta   Reference pose (inches, radians).
     * @param v_ref                     Reference linear velocity (in/s).
     * @param omega_ref                 Reference angular velocity (rad/s).
     * @return LTVOutput with corrected v and omega.
     */
    LTVOutput calculate(double cur_x, double cur_y, double cur_theta,
                        double ref_x, double ref_y, double ref_theta,
                        double v_ref, double omega_ref) const;

    /** Returns true if the current pose error is within tolerance. */
    bool atReference() const;

    /** Set the pose error tolerance for atReference(). */
    void setTolerance(double tol_x, double tol_y, double tol_theta);

private:
    GainTable gain_table_;

    // Last computed pose error for atReference()
    mutable double err_x_ = 0, err_y_ = 0, err_theta_ = 0;

    double tol_x_ = 1.0;       // 1 inch
    double tol_y_ = 1.0;       // 1 inch
    double tol_theta_ = 0.1;   // ~5.7 degrees
};

} // namespace control
