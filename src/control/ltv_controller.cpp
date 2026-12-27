// LTV unicycle controller, ported from WPILib (allwpilib-2026.2.1). See THIRD_PARTY.md.

#include "control/ltv_controller.hpp"
#include <cstring>
#include <cmath>
#include <cstdio>

namespace control {

// ─── Static Constructors ─────────────────────────────────────────────────────

Mat3x3 Mat3x3::zero() {
    Mat3x3 r;
    std::memset(r.m, 0, sizeof(r.m));
    return r;
}
Mat3x3 Mat3x3::identity() {
    Mat3x3 r = zero();
    r.m[0][0] = r.m[1][1] = r.m[2][2] = 1.0;
    return r;
}
Mat3x2 Mat3x2::zero() {
    Mat3x2 r;
    std::memset(r.m, 0, sizeof(r.m));
    return r;
}
Mat2x3 Mat2x3::zero() {
    Mat2x3 r;
    std::memset(r.m, 0, sizeof(r.m));
    return r;
}
Mat2x2 Mat2x2::zero() {
    Mat2x2 r;
    std::memset(r.m, 0, sizeof(r.m));
    return r;
}
Mat2x2 Mat2x2::identity() {
    Mat2x2 r = zero();
    r.m[0][0] = r.m[1][1] = 1.0;
    return r;
}

// ─── Matrix Multiplication ──────────────────────────────────────────────────

Mat3x3 mul33_33(const Mat3x3& a, const Mat3x3& b) {
    Mat3x3 r = Mat3x3::zero();
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++)
            for (int k = 0; k < 3; k++)
                r.m[i][j] += a.m[i][k] * b.m[k][j];
    return r;
}

Mat3x2 mul33_32(const Mat3x3& a, const Mat3x2& b) {
    Mat3x2 r = Mat3x2::zero();
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 2; j++)
            for (int k = 0; k < 3; k++)
                r.m[i][j] += a.m[i][k] * b.m[k][j];
    return r;
}

Mat3x3 mul32_23(const Mat3x2& a, const Mat2x3& b) {
    Mat3x3 r = Mat3x3::zero();
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++)
            for (int k = 0; k < 2; k++)
                r.m[i][j] += a.m[i][k] * b.m[k][j];
    return r;
}

Mat2x3 mul23_33(const Mat2x3& a, const Mat3x3& b) {
    Mat2x3 r = Mat2x3::zero();
    for (int i = 0; i < 2; i++)
        for (int j = 0; j < 3; j++)
            for (int k = 0; k < 3; k++)
                r.m[i][j] += a.m[i][k] * b.m[k][j];
    return r;
}

Mat2x2 mul23_32(const Mat2x3& a, const Mat3x2& b) {
    Mat2x2 r = Mat2x2::zero();
    for (int i = 0; i < 2; i++)
        for (int j = 0; j < 2; j++)
            for (int k = 0; k < 3; k++)
                r.m[i][j] += a.m[i][k] * b.m[k][j];
    return r;
}

Mat2x3 mul22_23(const Mat2x2& a, const Mat2x3& b) {
    Mat2x3 r = Mat2x3::zero();
    for (int i = 0; i < 2; i++)
        for (int j = 0; j < 3; j++)
            for (int k = 0; k < 2; k++)
                r.m[i][j] += a.m[i][k] * b.m[k][j];
    return r;
}

// ─── Matrix Add/Sub ─────────────────────────────────────────────────────────

Mat3x3 add33(const Mat3x3& a, const Mat3x3& b) {
    Mat3x3 r;
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++)
            r.m[i][j] = a.m[i][j] + b.m[i][j];
    return r;
}

Mat3x3 sub33(const Mat3x3& a, const Mat3x3& b) {
    Mat3x3 r;
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++)
            r.m[i][j] = a.m[i][j] - b.m[i][j];
    return r;
}

Mat2x2 add22(const Mat2x2& a, const Mat2x2& b) {
    Mat2x2 r;
    for (int i = 0; i < 2; i++)
        for (int j = 0; j < 2; j++)
            r.m[i][j] = a.m[i][j] + b.m[i][j];
    return r;
}

// ─── Transpose ──────────────────────────────────────────────────────────────

Mat3x3 transpose33(const Mat3x3& a) {
    Mat3x3 r;
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++)
            r.m[i][j] = a.m[j][i];
    return r;
}

Mat2x3 transpose32(const Mat3x2& a) {
    Mat2x3 r;
    for (int i = 0; i < 2; i++)
        for (int j = 0; j < 3; j++)
            r.m[i][j] = a.m[j][i];
    return r;
}

Mat3x2 transpose23(const Mat2x3& a) {
    Mat3x2 r;
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 2; j++)
            r.m[i][j] = a.m[j][i];
    return r;
}

Vec2 mul23_v3(const Mat2x3& m, const Vec3& v) {
    Vec2 r;
    for (int i = 0; i < 2; i++) {
        r.v[i] = 0;
        for (int j = 0; j < 3; j++)
            r.v[i] += m.m[i][j] * v.v[j];
    }
    return r;
}

double norm33(const Mat3x3& a) {
    double sum = 0;
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++)
            sum += a.m[i][j] * a.m[i][j];
    return std::sqrt(sum);
}

// ─── 3x3 LU Solve ──────────────────────────────────────────────────────────
// Solve A * X = B for X, where A, X, B are all 3x3.
// Uses partial pivoting.

static void lu_decompose3(const double A[3][3], double L[3][3], double U[3][3], int perm[3]) {
    // Copy A into U
    double work[3][3];
    for (int i = 0; i < 3; i++) {
        perm[i] = i;
        for (int j = 0; j < 3; j++) work[i][j] = A[i][j];
    }

    for (int k = 0; k < 3; k++) {
        // Partial pivot
        double maxVal = std::abs(work[k][k]);
        int maxRow = k;
        for (int i = k + 1; i < 3; i++) {
            if (std::abs(work[i][k]) > maxVal) {
                maxVal = std::abs(work[i][k]);
                maxRow = i;
            }
        }
        if (maxRow != k) {
            std::swap(perm[k], perm[maxRow]);
            for (int j = 0; j < 3; j++) std::swap(work[k][j], work[maxRow][j]);
        }

        if (std::abs(work[k][k]) < 1e-15) work[k][k] = 1e-15;

        for (int i = k + 1; i < 3; i++) {
            work[i][k] /= work[k][k];
            for (int j = k + 1; j < 3; j++)
                work[i][j] -= work[i][k] * work[k][j];
        }
    }

    // Extract L and U
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++) {
            if (i > j)      { L[i][j] = work[i][j]; U[i][j] = 0; }
            else if (i == j) { L[i][j] = 1.0;        U[i][j] = work[i][j]; }
            else             { L[i][j] = 0;           U[i][j] = work[i][j]; }
        }
}

Mat3x3 lu_solve33_33(const Mat3x3& A, const Mat3x3& B) {
    double L[3][3], U[3][3];
    int perm[3];
    lu_decompose3(A.m, L, U, perm);

    Mat3x3 X;
    for (int col = 0; col < 3; col++) {
        // Apply permutation to B column
        double pb[3];
        for (int i = 0; i < 3; i++) pb[i] = B.m[perm[i]][col];

        // Forward substitution: L * y = pb
        double y[3];
        for (int i = 0; i < 3; i++) {
            y[i] = pb[i];
            for (int j = 0; j < i; j++) y[i] -= L[i][j] * y[j];
        }

        // Back substitution: U * x = y
        double x[3];
        for (int i = 2; i >= 0; i--) {
            x[i] = y[i];
            for (int j = i + 1; j < 3; j++) x[i] -= U[i][j] * x[j];
            x[i] /= U[i][i];
        }

        for (int i = 0; i < 3; i++) X.m[i][col] = x[i];
    }
    return X;
}

Mat3x2 lu_solve33_32(const Mat3x3& A, const Mat3x2& B) {
    double L[3][3], U[3][3];
    int perm[3];
    lu_decompose3(A.m, L, U, perm);

    Mat3x2 X;
    for (int col = 0; col < 2; col++) {
        double pb[3];
        for (int i = 0; i < 3; i++) pb[i] = B.m[perm[i]][col];

        double y[3];
        for (int i = 0; i < 3; i++) {
            y[i] = pb[i];
            for (int j = 0; j < i; j++) y[i] -= L[i][j] * y[j];
        }

        double x[3];
        for (int i = 2; i >= 0; i--) {
            x[i] = y[i];
            for (int j = i + 1; j < 3; j++) x[i] -= U[i][j] * x[j];
            x[i] /= U[i][i];
        }

        for (int i = 0; i < 3; i++) X.m[i][col] = x[i];
    }
    return X;
}

// ─── 2x2 Cholesky ──────────────────────────────────────────────────────────

Mat2x2 cholesky22(const Mat2x2& A) {
    Mat2x2 L = Mat2x2::zero();
    L.m[0][0] = std::sqrt(A.m[0][0]);
    L.m[1][0] = A.m[1][0] / L.m[0][0];
    L.m[1][1] = std::sqrt(A.m[1][1] - L.m[1][0] * L.m[1][0]);
    return L;
}

Mat2x3 cholesky_solve22_23(const Mat2x2& L, const Mat2x3& B) {
    // Solve L * L^T * X = B
    // Step 1: L * Y = B  (forward sub)
    // Step 2: L^T * X = Y (back sub)
    Mat2x3 Y = Mat2x3::zero();
    Mat2x3 X = Mat2x3::zero();

    for (int col = 0; col < 3; col++) {
        // Forward: L * y = b
        Y.m[0][col] = B.m[0][col] / L.m[0][0];
        Y.m[1][col] = (B.m[1][col] - L.m[1][0] * Y.m[0][col]) / L.m[1][1];

        // Back: L^T * x = y, where L^T[0][1] = L[1][0]
        X.m[1][col] = Y.m[1][col] / L.m[1][1];
        X.m[0][col] = (Y.m[0][col] - L.m[1][0] * X.m[1][col]) / L.m[0][0];
    }
    return X;
}

// ─── 5x5 Matrix Exponential (Scaling and Squaring) ──────────────────────────
// Used for discretizing [A B; 0 0] augmented system.

struct Mat5x5 {
    double m[5][5];
    static Mat5x5 zero() {
        Mat5x5 r;
        std::memset(r.m, 0, sizeof(r.m));
        return r;
    }
    static Mat5x5 identity() {
        Mat5x5 r = zero();
        for (int i = 0; i < 5; i++) r.m[i][i] = 1.0;
        return r;
    }
};

static Mat5x5 mul55(const Mat5x5& a, const Mat5x5& b) {
    Mat5x5 r = Mat5x5::zero();
    for (int i = 0; i < 5; i++)
        for (int j = 0; j < 5; j++)
            for (int k = 0; k < 5; k++)
                r.m[i][j] += a.m[i][k] * b.m[k][j];
    return r;
}

static Mat5x5 add55(const Mat5x5& a, const Mat5x5& b) {
    Mat5x5 r;
    for (int i = 0; i < 5; i++)
        for (int j = 0; j < 5; j++)
            r.m[i][j] = a.m[i][j] + b.m[i][j];
    return r;
}

static Mat5x5 scale55(const Mat5x5& a, double s) {
    Mat5x5 r;
    for (int i = 0; i < 5; i++)
        for (int j = 0; j < 5; j++)
            r.m[i][j] = a.m[i][j] * s;
    return r;
}

static double norm55_inf(const Mat5x5& a) {
    double mx = 0;
    for (int i = 0; i < 5; i++) {
        double row_sum = 0;
        for (int j = 0; j < 5; j++) row_sum += std::abs(a.m[i][j]);
        if (row_sum > mx) mx = row_sum;
    }
    return mx;
}

// Matrix exponential: scaling and squaring with a 12-term Taylor series.
static Mat5x5 expm55(const Mat5x5& M) {
    // Scaling: find s such that ||M / 2^s|| < 1
    double nrm = norm55_inf(M);
    int s = 0;
    if (nrm > 0.5) {
        s = (int)std::ceil(std::log2(nrm * 2.0));
        if (s < 0) s = 0;
    }

    double scale = 1.0;
    for (int i = 0; i < s; i++) scale *= 2.0;

    Mat5x5 A = scale55(M, 1.0 / scale);

    // Taylor series: exp(A) ≈ I + A + A²/2! + A³/3! + ... + A^12/12!
    Mat5x5 result = Mat5x5::identity();
    Mat5x5 term = Mat5x5::identity();
    for (int n = 1; n <= 12; n++) {
        term = mul55(term, A);
        term = scale55(term, 1.0 / n);
        result = add55(result, term);
    }

    // Squaring: exp(M) = (exp(M/2^s))^(2^s)
    for (int i = 0; i < s; i++) {
        result = mul55(result, result);
    }

    return result;
}

void discretizeAB(const Mat3x3& contA, const Mat3x2& contB, double dt,
                  Mat3x3& discA, Mat3x2& discB) {
    // Build augmented 5x5: M = [A B; 0 0] * dt
    Mat5x5 M = Mat5x5::zero();
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++)
            M.m[i][j] = contA.m[i][j] * dt;
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 2; j++)
            M.m[i][3 + j] = contB.m[i][j] * dt;

    Mat5x5 phi = expm55(M);

    // Extract discA (top-left 3x3) and discB (top-right 3x2)
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++)
            discA.m[i][j] = phi.m[i][j];
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 2; j++)
            discB.m[i][j] = phi.m[i][3 + j];
}

// ─── DARE Solver (SDA) ─────────────────────────────────────────────────────
// Implements the Structure-preserving Doubling Algorithm from:
// E. K.-W. Chu et al., "Structure-Preserving Algorithms for Periodic
// Discrete-Time Algebraic Riccati Equations", 2004.

Mat3x3 solveDARE(const Mat3x3& A, const Mat3x2& B, const Mat3x3& Q,
                 const Mat2x2& R_chol) {
    // G₀ = B R⁻¹ Bᵀ
    // R⁻¹ = solve via Cholesky: we need (L Lᵀ)⁻¹ = Lᵀ⁻¹ L⁻¹
    // B R⁻¹ Bᵀ: compute R⁻¹ Bᵀ first, then B * (R⁻¹ Bᵀ)

    Mat2x3 Bt = transpose32(B);

    // Solve R * X = Bᵀ for X  =>  X = R⁻¹ Bᵀ
    Mat2x3 RinvBt = cholesky_solve22_23(R_chol, Bt);

    // G₀ = B * (R⁻¹ Bᵀ)
    Mat3x3 G_k = mul32_23(B, RinvBt);

    Mat3x3 A_k = A;
    Mat3x3 H_k = Q;
    Mat3x3 H_k1 = Q;

    for (int iter = 0; iter < 100; iter++) {
        H_k = H_k1;

        // W = I + Gₖ Hₖ
        Mat3x3 W = add33(Mat3x3::identity(), mul33_33(G_k, H_k));

        // V₁ = W⁻¹ Aₖ  (solve W * V₁ = Aₖ)
        Mat3x3 V1 = lu_solve33_33(W, A_k);

        // V₂ = W⁻¹ Gₖ  (solve W * V₂ = Gₖ)
        Mat3x3 V2 = lu_solve33_33(W, G_k);

        // Gₖ₊₁ = Gₖ + Aₖ V₂ Aₖᵀ
        Mat3x3 At = transpose33(A_k);
        G_k = add33(G_k, mul33_33(mul33_33(A_k, V2), At));

        // Hₖ₊₁ = Hₖ + V₁ᵀ Hₖ Aₖ
        Mat3x3 V1t = transpose33(V1);
        H_k1 = add33(H_k, mul33_33(mul33_33(V1t, H_k), A_k));

        // Aₖ₊₁ = Aₖ V₁
        A_k = mul33_33(A_k, V1);

        // Convergence check: |Hₖ₊₁ − Hₖ| < ε |Hₖ₊₁|
        double diff = norm33(sub33(H_k1, H_k));
        double ref_norm = norm33(H_k1);
        if (diff < 1e-10 * ref_norm) {
            break;
        }
    }

    return H_k1;
}

// ─── Gain Table ─────────────────────────────────────────────────────────────

void GainTable::insert(double velocity, const Mat2x3& K) {
    table_[velocity] = K;
}

Mat2x3 GainTable::lookup(double velocity) const {
    if (table_.empty()) return Mat2x3::zero();

    auto upper = table_.upper_bound(velocity);
    if (upper == table_.begin()) return upper->second;
    if (upper == table_.end()) return (--upper)->second;

    auto lower = upper;
    --lower;

    // Linear interpolation
    double t = (velocity - lower->first) / (upper->first - lower->first);
    Mat2x3 result;
    for (int i = 0; i < 2; i++)
        for (int j = 0; j < 3; j++)
            result.m[i][j] = lower->second.m[i][j] +
                             t * (upper->second.m[i][j] - lower->second.m[i][j]);
    return result;
}

// ─── LTV Unicycle Controller ────────────────────────────────────────────────

LTVUnicycleController::LTVUnicycleController(
    const double Qelems[3], const double Relems[2],
    double dt, double maxVelocity) {

    std::printf("[LTV] Building gain table (dt=%.3f, maxV=%.1f in/s)...\n",
                dt, maxVelocity);

    // Build Q using Bryson's rule: Q_ii = 1 / tolerance_i^2
    Mat3x3 Q = Mat3x3::zero();
    for (int i = 0; i < 3; i++)
        Q.m[i][i] = 1.0 / (Qelems[i] * Qelems[i]);

    // Build R using Bryson's rule
    Mat2x2 R = Mat2x2::zero();
    R.m[0][0] = 1.0 / (Relems[0] * Relems[0]);
    R.m[1][1] = 1.0 / (Relems[1] * Relems[1]);

    // Cholesky factorization of R (used by DARE)
    Mat2x2 R_chol = cholesky22(R);

    // Unicycle model linearized around θ = 0:
    //     [0  0  0]              [1  0]
    // A = [0  0  v]          B = [0  0]
    //     [0  0  0]              [0  1]
    Mat3x3 contA = Mat3x3::zero();
    Mat3x2 contB = Mat3x2::zero();
    contB.m[0][0] = 1.0;  // dx/dv = cos(0) = 1
    contB.m[2][1] = 1.0;  // dtheta/domega = 1

    // Step size for the gain table. WPILib uses 0.01 m/s ≈ 0.394 in/s.
    // Using 0.5 in/s for reasonable table size with inch units.
    double step = 0.5;

    int count = 0;
    for (double vel = -maxVelocity; vel < maxVelocity; vel += step) {
        // The DARE is ill-conditioned near v=0, so clamp to a small value
        if (std::abs(vel) < 0.01) {
            contA.m[1][2] = 0.01;
        } else {
            contA.m[1][2] = vel;
        }

        Mat3x3 discA;
        Mat3x2 discB;
        discretizeAB(contA, contB, dt, discA, discB);

        Mat3x3 S = solveDARE(discA, discB, Q, R_chol);

        // K = (BᵀSB + R)⁻¹ BᵀSA
        Mat2x3 BtS = mul23_33(transpose32(discB), S);
        Mat2x2 BtSB_R = add22(mul23_32(BtS, discB), R);
        Mat2x3 BtSA = mul23_33(BtS, discA);

        // Solve (BᵀSB + R) * K = BᵀSA via Cholesky
        Mat2x2 L = cholesky22(BtSB_R);
        Mat2x3 K = cholesky_solve22_23(L, BtSA);

        gain_table_.insert(vel, K);
        count++;
    }

    std::printf("[LTV] Gain table built: %d entries\n", count);
}

LTVOutput LTVUnicycleController::calculate(
    double cur_x, double cur_y, double cur_theta,
    double ref_x, double ref_y, double ref_theta,
    double v_ref, double omega_ref) const {

    // Compute pose error in robot frame (clockwise rotation by cur_theta)
    // This matches WPILib's Pose2d::RelativeTo which expresses the "other"
    // pose in the "this" pose's coordinate frame.
    double dx = ref_x - cur_x;
    double dy = ref_y - cur_y;
    double cos_th = std::cos(cur_theta);
    double sin_th = std::sin(cur_theta);

    err_x_ =  cos_th * dx + sin_th * dy;
    err_y_ = -sin_th * dx + cos_th * dy;
    err_theta_ = ref_theta - cur_theta;

    // Normalize heading error to [-pi, pi]
    while (err_theta_ >  M_PI) err_theta_ -= 2.0 * M_PI;
    while (err_theta_ < -M_PI) err_theta_ += 2.0 * M_PI;

    // Lookup the gain matrix for the current reference velocity
    Mat2x3 K = gain_table_.lookup(v_ref);

    // u = K * e
    Vec3 e = {err_x_, err_y_, err_theta_};
    Vec2 u = mul23_v3(K, e);

    return {v_ref + u.v[0], omega_ref + u.v[1]};
}

bool LTVUnicycleController::atReference() const {
    return std::abs(err_x_) < tol_x_ &&
           std::abs(err_y_) < tol_y_ &&
           std::abs(err_theta_) < tol_theta_;
}

void LTVUnicycleController::setTolerance(double tol_x, double tol_y, double tol_theta) {
    tol_x_ = tol_x;
    tol_y_ = tol_y;
    tol_theta_ = tol_theta;
}

} // namespace control
