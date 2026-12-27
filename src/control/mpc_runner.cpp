#include "control/mpc_runner.hpp"
#include "control/mpc_config.hpp"
#include "control/tunables.hpp"
#include "control/adrc.hpp"
#include "estimation/localization.hpp"
#include "hal/globals.hpp"
#include "hal/ports.hpp"
#include "pros/rtos.hpp"
#include "main.h"
#include <cmath>
#include <cstdio>
#include <algorithm>
#include <atomic>
#include <memory>

#if ACTIVE_MPC_STACK == 10
#include "control/ltv_controller.hpp"
#endif

namespace control {

static MpcLogData current_mpc_log{};

MpcLogData get_mpc_log() {
    return current_mpc_log;
}

char mpc_status[64] = "IDLE";
const char* solver_status_msg = "None";
static std::atomic<bool> is_running{false};
static std::atomic<bool> should_stop{false};
static pros::Task* mpc_task_ptr = nullptr;
static void setMpcStatus(const char* status, const char* solver = nullptr) {
    if (status && *status) {
        std::snprintf(mpc_status, sizeof(mpc_status), "%s", status);
        std::printf("[MPC Status] %s\n", status);
    }
    if (solver) {
        solver_status_msg = solver;
        std::printf("[MPC Solver] %s\n", solver);
    }
}

static bool allFinite(const double* data, std::size_t count) {
    for (std::size_t i = 0; i < count; ++i) {
        if (!std::isfinite(data[i])) {
            return false;
        }
    }
    return true;
}

static bool isTrajectorySane(const std::vector<TrajectoryPoint>& trajectory) {
    if (trajectory.empty()) return false;

    constexpr double kMaxAbsTheta = 64.0 * M_PI;
    constexpr double kMaxAbsVelocity = 1.0e4;
    constexpr double kMaxAbsOmega = 1.0e3;
    constexpr double kMaxAbsCurvature = 1.0e3;

    double last_t = trajectory.front().t;
    const auto& first = trajectory.front();
    if (!std::isfinite(first.t) || !std::isfinite(first.x) || !std::isfinite(first.y) ||
        !std::isfinite(first.theta) || !std::isfinite(first.v) ||
        !std::isfinite(first.omega) || !std::isfinite(first.curvature)) {
        return false;
    }

    if (std::abs(first.theta) > kMaxAbsTheta ||
        std::abs(first.v) > kMaxAbsVelocity ||
        std::abs(first.omega) > kMaxAbsOmega ||
        std::abs(first.curvature) > kMaxAbsCurvature) {
        return false;
    }

    for (std::size_t i = 1; i < trajectory.size(); ++i) {
        const auto& p = trajectory[i];
        if (!std::isfinite(p.t) || !std::isfinite(p.x) || !std::isfinite(p.y) ||
            !std::isfinite(p.theta) || !std::isfinite(p.v) ||
            !std::isfinite(p.omega) || !std::isfinite(p.curvature)) {
            return false;
        }
        if (p.t < last_t) return false;
        if (std::abs(p.theta) > kMaxAbsTheta ||
            std::abs(p.v) > kMaxAbsVelocity ||
            std::abs(p.omega) > kMaxAbsOmega ||
            std::abs(p.curvature) > kMaxAbsCurvature) {
            return false;
        }
        last_t = p.t;
    }

    return true;
}

#if ACTIVE_MPC_STACK != 10
static const char* mpc_status_to_string(MPC_EXIT_STATUS status) {
    switch ((int)status) {
        case 0: return "Converged";
        case 1: return "MaxIter";
        case 2: return "TimeLimit";
        case 3: return "CostEvalFail";
        case 4: return "NaN/Inf";
        default: return "Unknown";
    }
}
#endif // ACTIVE_MPC_STACK != 10

constexpr double MPC_DT = 0.02;         // Must match solver baked-in dt

// --- PathTracker Implementation ---

PathTracker::PathTracker(std::vector<Pose>&& global_path, double cruise_speed) 
    : path(std::move(global_path)), arc_pos(0.0), v_desired(cruise_speed) {
    if (path.empty()) path.push_back({0,0,0}); 
}

Pose PathTracker::lerp(const Pose& p1, const Pose& p2, double t) const {
    Pose p;
    p.x = p1.x + t * (p2.x - p1.x);
    p.y = p1.y + t * (p2.y - p1.y);
    // Shortest path angle interpolation
    double diff = p2.theta - p1.theta;
    while (diff >  M_PI) diff -= 2*M_PI;
    while (diff < -M_PI) diff += 2*M_PI;
    p.theta = p1.theta + t * diff;
    return p;
}

void PathTracker::advance(const lemlib::Pose& robot_pose) {
    double best_s = arc_pos;
    double best_d2 = 1e9;
    
    int start_seg = segmentAt(arc_pos);
    double s = 0;
    
    for (int i = 0; i < start_seg; i++) {
        s += std::hypot(path[i+1].x - path[i].x, path[i+1].y - path[i].y);
    }
    
    for (int i = start_seg; i < (int)path.size()-1; i++) {
        double dx = path[i+1].x - path[i].x;
        double dy = path[i+1].y - path[i].y;
        double seg_len = std::hypot(dx, dy);
        
        double t = ((robot_pose.x - path[i].x)*dx + 
                    (robot_pose.y - path[i].y)*dy) / (seg_len*seg_len + 1e-12);
        t = std::max(0.0, std::min(1.0, t));
        double px = path[i].x + t*dx;
        double py = path[i].y + t*dy;
        double d2 = (robot_pose.x-px)*(robot_pose.x-px) + 
                     (robot_pose.y-py)*(robot_pose.y-py);
        if (d2 < best_d2) { best_d2 = d2; best_s = s + t*seg_len; }
        s += seg_len;
        if (s - arc_pos > v_desired * 0.5) break; 
    }
    arc_pos = best_s;
}

void PathTracker::extractReference(PathReference& ref) {
    for (int k = 0; k < ACTIVE_MPC_HORIZON; k++) {
        double future_s = arc_pos + k * v_desired * MPC_DT;
        ref.poses[k] = poseAtArcLength(future_s);
        
        // Braking logic
        double dist_to_end = totalArcLength() - future_s;
        if (dist_to_end < v_desired) {
            ref.v_ref[k] = v_desired * (dist_to_end / v_desired); 
            if (ref.v_ref[k] < 0) ref.v_ref[k] = 0;
        } else {
            ref.v_ref[k] = v_desired;
        }
    }
    
    // Calculate curvature using discrete approximation
    for (int k = 0; k < ACTIVE_MPC_HORIZON - 1; k++) {
        double dtheta = ref.poses[k+1].theta - ref.poses[k].theta;
        while (dtheta >  M_PI) dtheta -= 2*M_PI;
        while (dtheta < -M_PI) dtheta += 2*M_PI;
        ref.omega_ref[k] = dtheta / MPC_DT;
        // Curvature = omega / v
        ref.curvature_ref[k] = (std::abs(ref.v_ref[k]) > 0.1) ? ref.omega_ref[k] / ref.v_ref[k] : 0.0;
    }
    ref.v_ref[ACTIVE_MPC_HORIZON - 1]     = ref.v_ref[ACTIVE_MPC_HORIZON - 2];
    ref.omega_ref[ACTIVE_MPC_HORIZON - 1] = ref.omega_ref[ACTIVE_MPC_HORIZON - 2];
    ref.curvature_ref[ACTIVE_MPC_HORIZON - 1] = ref.curvature_ref[ACTIVE_MPC_HORIZON - 2];
}

bool PathTracker::isFinished() const {
    return arc_pos >= totalArcLength() - 1.0; 
}

Pose PathTracker::poseAtArcLength(double s) const {
    double acc = 0;
    s = std::max(0.0, std::min(s, totalArcLength()));
    for (int i = 0; i < (int)path.size()-1; i++) {
        double seg = std::hypot(path[i+1].x - path[i].x,
                                path[i+1].y - path[i].y);
        if (acc + seg >= s) {
            double t = (seg > 1e-9) ? (s - acc) / seg : 0.0;
            return lerp(path[i], path[i+1], t);
        }
        acc += seg;
    }
    return path.back();
}

int PathTracker::segmentAt(double s) const {
    double acc = 0;
    for (int i = 0; i < (int)path.size()-1; i++) {
        double seg = std::hypot(path[i+1].x - path[i].x,
                                path[i+1].y - path[i].y);
        if (acc + seg >= s) return i;
        acc += seg;
    }
    return (int)path.size() - 2;
}

double PathTracker::totalArcLength() const {
    double len = 0;
    for (int i = 0; i < (int)path.size()-1; i++)
        len += std::hypot(path[i+1].x - path[i].x, path[i+1].y - path[i].y);
    return len;
}

// --- MPC Async Runner ---

#if ACTIVE_MPC_STACK != 10
static void packParameters(double params[MPC_NUM_PARAMETERS],
                           const MpcState& state,
                           const PathReference& ref) {

    int idx = 0;
#if ACTIVE_MPC_STACK == 3 || ACTIVE_MPC_STACK == 4
    params[idx++] = state.x;
    params[idx++] = state.y;
    params[idx++] = state.theta;
    
    // Stacks 3 and 4 expect sequences of 6 parameters per horizon step
    for (int k = 0; k < ACTIVE_MPC_HORIZON; k++) {
        params[idx++] = ref.poses[k].x;
        params[idx++] = ref.poses[k].y;
        params[idx++] = ref.poses[k].theta;
        params[idx++] = ref.v_ref[k];
        params[idx++] = ref.omega_ref[k];
        params[idx++] = ref.curvature_ref[k]; 
    }
    
    // Tuning Weights
    params[idx++] = tunables::mpc_Q_x;
    params[idx++] = tunables::mpc_Q_y;
    params[idx++] = tunables::mpc_Q_theta;
    
    params[idx++] = tunables::mpc_R_v;
    params[idx++] = tunables::mpc_R_w;
    
    params[idx++] = tunables::mpc_QN_x;
    params[idx++] = tunables::mpc_QN_y;
    params[idx++] = tunables::mpc_QN_theta;
    
    params[idx++] = tunables::mpc_v_max;
    params[idx++] = tunables::mpc_w_max;

#elif ACTIVE_MPC_STACK == 6
    params[idx++] = state.x;
    params[idx++] = state.y;
    params[idx++] = state.theta;
    params[idx++] = state.v_actual; 
    params[idx++] = state.omega_actual;
    
    for (int k = 0; k < ACTIVE_MPC_HORIZON; k++) {
        params[idx++] = ref.poses[k].x;
        params[idx++] = ref.poses[k].y;
        params[idx++] = ref.poses[k].theta;
        params[idx++] = ref.v_ref[k];
        params[idx++] = ref.omega_ref[k];
        params[idx++] = ref.curvature_ref[k]; 
    }
    
    // Tuning Weights
    params[idx++] = tunables::mpc_Q_x;
    params[idx++] = tunables::mpc_Q_y;
    params[idx++] = tunables::mpc_Q_theta;
    params[idx++] = tunables::mpc_Q_v;
    params[idx++] = tunables::mpc_Q_w;
    
    params[idx++] = tunables::mpc_R_v;
    params[idx++] = tunables::mpc_R_w;
    
    params[idx++] = tunables::mpc_QN_x;
    params[idx++] = tunables::mpc_QN_y;
    params[idx++] = tunables::mpc_QN_theta;
    params[idx++] = tunables::mpc_QN_v;
    params[idx++] = tunables::mpc_QN_w;
#endif

#if MPC_ENFORCE_PACK_COUNT
    if (idx != MPC_NUM_PARAMETERS) {
        std::snprintf(mpc_status, sizeof(mpc_status), "PACK_%d_%d", idx, (int)MPC_NUM_PARAMETERS);
        std::printf("[MPC Error] Parameter pack mismatch: %d expected %d\n", idx, (int)MPC_NUM_PARAMETERS);
        while (true) pros::delay(100);
    }
#endif
}
#endif // ACTIVE_MPC_STACK != 10

static double motorRpmToVelocity(double rpm) {
    // RPM to inches per second
    // (rpm / gear_ratio) * (2*pi*r) / 60
    return (rpm / hal::GEAR_RATIO) * (M_PI * hal::WHEEL_DIAMETER) / 60.0;
}

// Routes and LemLib use compass headings (0 = +y, clockwise). The controllers use math
// angles (0 = +x, counterclockwise). This converts the reference in place and returns the
// robot's angle, on the same turn as the first reference pose.
static double toMathAngles(PathReference& ref, double heading_deg) {
    for (int k = 0; k < ACTIVE_MPC_HORIZON; k++) {
        ref.poses[k].theta = M_PI_2 - ref.poses[k].theta;
        if (k > 0) {
            double step = ref.poses[k].theta - ref.poses[k - 1].theta;
            ref.poses[k].theta -= 2.0 * M_PI * std::round(step / (2.0 * M_PI));
        }
        ref.omega_ref[k] = -ref.omega_ref[k];
        ref.curvature_ref[k] = -ref.curvature_ref[k];
    }
    double theta = M_PI_2 - heading_deg * (M_PI / 180.0);
    return theta - 2.0 * M_PI * std::round((theta - ref.poses[0].theta) / (2.0 * M_PI));
}

#if ACTIVE_MPC_STACK != 10
// Turns the first solver output into speed commands.
static void solverToSpeeds(const std::vector<double>& u, double& v_cmd, double& omega_cmd) {
#if ACTIVE_MPC_STACK == 6
    // Accelerations, added to the last command
    v_cmd += u[0] * MPC_DT;
    omega_cmd += u[1] * MPC_DT;
#else
    // Fractions of the maximum speeds
    v_cmd = u[0] * tunables::mpc_v_max;
    omega_cmd = u[1] * tunables::mpc_w_max;
#endif
    v_cmd = std::clamp(v_cmd, -tunables::mpc_v_max, tunables::mpc_v_max);
    omega_cmd = std::clamp(omega_cmd, -tunables::mpc_w_max, tunables::mpc_w_max);
}
#endif

// The actual task that runs in the background for Pose paths
void mpcTask(void* param) {
    if (!param) {
        is_running = false;
        return;
    }
    while (estimation::is_calibrating.load()) {
        snprintf(mpc_status, sizeof(mpc_status), "WAIT_CALIB");
        pros::delay(100);
    }
    
    auto* args = reinterpret_cast<std::pair<std::vector<Pose>, double>*>(param);
    std::vector<Pose> globalPath = std::move(args->first);
    double cruise_speed = args->second;
    delete args;

#if ACTIVE_MPC_STACK == 10
    // ─── LTV-Unicycle Controller Path ────────────────────────────────────
    // WPILib defaults scaled to inches: x=0.0625m≈2.46in, y=0.125m≈4.92in
    double Qelems[3] = {2.46, 4.92, 2.0};   // {x_tol, y_tol, theta_tol}
    double Relems[2] = {39.37, 2.0};         // {v_tol (1m/s≈39.37in/s), omega_tol}
    LTVUnicycleController ltv(Qelems, Relems, MPC_DT, tunables::mpc_v_max);
#else
    MpcCache* cache = mpc_new();
    if (!cache) {
        snprintf(mpc_status, sizeof(mpc_status), "CACHE_ALLOC_FAIL");
        std::printf("[MPC Error] Failed to allocate MPC cache\n");
        is_running = false;
        return;
    }

    std::vector<double> u(MPC_NUM_DECISION_VARIABLES, 0.0);
    std::vector<double> params(MPC_NUM_PARAMETERS, 0.0);
#endif
    auto ref = std::make_unique<PathReference>();
    
    PathTracker tracker(std::move(globalPath), cruise_speed);
    
    start_adrc_task();
    double v_cmd = 0.0, omega_cmd = 0.0;
    
    snprintf(mpc_status, sizeof(mpc_status), "RUNNING");
    std::printf("[MPC] Task Started\n");
    
    while (!tracker.isFinished() && !should_stop.load()) {
        lemlib::Pose mcl_pose = estimation::getRobotPose();
        
        if (!std::isfinite(mcl_pose.x) || !std::isfinite(mcl_pose.y) || !std::isfinite(mcl_pose.theta)) {
            snprintf(mpc_status, sizeof(mpc_status), "SENSOR_INVALID");
            pros::delay(20);
            continue;
        }

        tracker.advance(mcl_pose);
        tracker.extractReference(*ref);
        double theta_rad = toMathAngles(*ref, mcl_pose.theta);

#if ACTIVE_MPC_STACK == 10
        LTVOutput ltv_out = ltv.calculate(
            mcl_pose.x, mcl_pose.y, theta_rad,
            ref->poses[0].x, ref->poses[0].y, ref->poses[0].theta,
            ref->v_ref[0], ref->omega_ref[0]);

        v_cmd = std::clamp(ltv_out.v, -tunables::mpc_v_max, tunables::mpc_v_max);
        omega_cmd = std::clamp(ltv_out.omega, -tunables::mpc_w_max, tunables::mpc_w_max);
        solver_status_msg = "LTV_OK";
#else
        double v_left_actual = motorRpmToVelocity(hal::left_drive.get_actual_velocity());
        double v_right_actual = motorRpmToVelocity(hal::right_drive.get_actual_velocity());

        MpcState mpc_state = {
            mcl_pose.x, mcl_pose.y, theta_rad,
            (v_left_actual + v_right_actual) / 2.0,
            (v_right_actual - v_left_actual) / (hal::TRACK_WIDTH_IN)
        };
        
        packParameters(params.data(), mpc_state, *ref);
        
        // Shift warm-start inputs
        for (int i = 0; i < (int)u.size() - 2; i++) u[i] = u[i + 2];
        u[u.size()-2] = u[u.size()-4]; u[u.size()-1] = u[u.size()-3];
        
        auto status = mpc_solve(cache, u.data(), params.data(), nullptr, nullptr);
        solver_status_msg = mpc_status_to_string(status.exit_status);
        
        if (isFatalSolverError(status.exit_status)) {
            snprintf(mpc_status, sizeof(mpc_status), "SOLVER_FATAL");
            v_cmd = omega_cmd = 0.0;
            set_adrc_targets(0, 0);
            std::fill(u.begin(), u.end(), 0.0);
            pros::delay(20);
            continue;
        }
        snprintf(mpc_status, sizeof(mpc_status), "RUNNING");
        
        solverToSpeeds(u, v_cmd, omega_cmd);
#endif

        current_mpc_log.actual_x = mcl_pose.x;
        current_mpc_log.actual_y = mcl_pose.y;
        current_mpc_log.actual_theta = theta_rad;
        current_mpc_log.target_x = ref->poses[0].x;
        current_mpc_log.target_y = ref->poses[0].y;
        current_mpc_log.target_theta = ref->poses[0].theta;
        current_mpc_log.cmd_v = v_cmd;
        current_mpc_log.cmd_omega = omega_cmd;
        current_mpc_log.target_v = ref->v_ref[0];
        current_mpc_log.target_omega = ref->omega_ref[0];

        double v_left_cmd  = v_cmd - omega_cmd * hal::TRACK_WIDTH_IN / 2.0;
        double v_right_cmd = v_cmd + omega_cmd * hal::TRACK_WIDTH_IN / 2.0;

        set_adrc_targets(v_left_cmd, v_right_cmd);
        pros::delay(20);
    }
    
    snprintf(mpc_status, sizeof(mpc_status), "FINISHED");
    std::printf("[MPC] Task Finished\n");
    stop_adrc_task();
    hal::left_drive.move_voltage(0);
    hal::right_drive.move_voltage(0);
#if ACTIVE_MPC_STACK != 10
    mpc_free(cache);
#endif
    is_running = false;
}

void followPathAsync(const std::vector<Pose>& globalPath, double cruise_speed) {
    if (is_running.load()) stopPath();
    uint32_t now = pros::millis();
    while (is_running.load()) pros::Task::delay_until(&now, 10);
    if (mpc_task_ptr != nullptr) {
        delete mpc_task_ptr;
        mpc_task_ptr = nullptr;
    }

    is_running = true;
    should_stop = false;

    auto* args = new std::pair<std::vector<Pose>, double>(globalPath, cruise_speed);
    mpc_task_ptr = new pros::Task(mpcTask, args, TASK_PRIORITY_DEFAULT - 1, 32768, "MPC Runner");
}

void stopPath() {
    should_stop = true;
}

bool isPathDone() {
    return !is_running;
}

// --- TrajectoryTracker Implementation ---

TrajectoryTracker::TrajectoryTracker(std::vector<TrajectoryPoint>&& traj)
    : trajectory(std::move(traj)), current_time(0.0) {
    if (trajectory.empty()) trajectory.push_back({0,0,0,0,0,0,0});
}

TrajectoryPoint TrajectoryTracker::lerp(const TrajectoryPoint& p1, const TrajectoryPoint& p2, double t) const {
    TrajectoryPoint p;
    p.t = p1.t + t * (p2.t - p1.t);
    p.x = p1.x + t * (p2.x - p1.x);
    p.y = p1.y + t * (p2.y - p1.y);
    double diff = p2.theta - p1.theta;
    while (diff >  M_PI) diff -= 2*M_PI;
    while (diff < -M_PI) diff += 2*M_PI;
    p.theta = p1.theta + t * diff;
    p.v = p1.v + t * (p2.v - p1.v);
    p.omega = p1.omega + t * (p2.omega - p1.omega);
    p.curvature = p1.curvature + t * (p2.curvature - p1.curvature);
    return p;
}

void TrajectoryTracker::advance(double elapsed_time) {
    current_time = elapsed_time;
}

TrajectoryPoint TrajectoryTracker::pointAtTime(double t) const {
    if (t <= trajectory.front().t) return trajectory.front();
    if (t >= trajectory.back().t) return trajectory.back();
    
    // Linear search since points are ~0.02s apart and total size is maybe ~200
    for (size_t i = 0; i < trajectory.size() - 1; i++) {
        if (trajectory[i+1].t >= t) {
            double ratio = (t - trajectory[i].t) / (trajectory[i+1].t - trajectory[i].t + 1e-9);
            return lerp(trajectory[i], trajectory[i+1], ratio);
        }
    }
    return trajectory.back();
}

void TrajectoryTracker::extractReference(PathReference& ref) const {
    for (int k = 0; k < ACTIVE_MPC_HORIZON; k++) {
        double future_t = current_time + k * MPC_DT; 
        TrajectoryPoint p = pointAtTime(future_t);
        ref.poses[k] = {p.x, p.y, p.theta};
        ref.v_ref[k] = p.v;
        ref.omega_ref[k] = p.omega;
        ref.curvature_ref[k] = p.curvature;
    }
}

bool TrajectoryTracker::isFinished() const {
    return current_time >= trajectory.back().t;
}

void mpcTrajectoryTask(void* param) {
    if (!param) {
        is_running = false;
        return;
    }

    while (estimation::is_calibrating.load()) {
        setMpcStatus("WAIT_CALIB");
        pros::delay(100);
    }
    
    auto* args = reinterpret_cast<std::vector<TrajectoryPoint>*>(param);
    if (args->empty()) {
        delete args;
        is_running = false;
        return;
    }
    std::vector<TrajectoryPoint> traj = std::move(*args);
    delete args;

#if MPC_STRICT_TRAJECTORY_SEMANTIC_VALIDATION
    if (!isTrajectorySane(traj)) {
        snprintf(mpc_status, sizeof(mpc_status), "TRAJ:INVALID");
        std::printf("[MPC Error] Trajectory failed sanity check!\n");
        solver_status_msg = "InvalidTrajectory";
        is_running = false;
        return;
    }
#endif

    TrajectoryTracker tracker(std::move(traj));

#if ACTIVE_MPC_STACK == 10
    // ─── LTV-Unicycle Controller for Trajectory Tracking ─────────────────
    double Qelems[3] = {2.46, 4.92, 2.0};
    double Relems[2] = {39.37, 2.0};
    LTVUnicycleController ltv(Qelems, Relems, MPC_DT, tunables::mpc_v_max);
    setMpcStatus("RUNNING", "LTV");
#elif USE_TRAJ_MPC
    MpcCache* cache = mpc_new();
    if (!cache) {
        setMpcStatus("CACHE_ALLOC_FAIL");
        is_running = false;
        return;
    }
    std::vector<double> u(MPC_NUM_DECISION_VARIABLES, 0.0);
    std::vector<double> params(MPC_NUM_PARAMETERS, 0.0);
    int fatal_count = 0;
    setMpcStatus("RUNNING", "MPC");
#else
    setMpcStatus("TRACK_FALLBACK", "Fallback");
#endif
    PathReference ref{};
    
    start_adrc_task();
    uint32_t start_time = pros::millis();
    uint32_t now = start_time;
    double v_cmd = 0.0, omega_cmd = 0.0;
    
    while (!tracker.isFinished() && !should_stop.load()) {
        double elapsed_s = (pros::millis() - start_time) / 1000.0;
        lemlib::Pose mcl_pose = estimation::getRobotPose();
        
        if (!std::isfinite(mcl_pose.x) || !std::isfinite(mcl_pose.y) || !std::isfinite(mcl_pose.theta)) {
            snprintf(mpc_status, sizeof(mpc_status), "SENSOR_INVALID");
            pros::delay(20);
            continue;
        }

        tracker.advance(elapsed_s);
        tracker.extractReference(ref);
        double theta_rad = toMathAngles(ref, mcl_pose.theta);

#if ACTIVE_MPC_STACK == 10
        LTVOutput ltv_out = ltv.calculate(
            mcl_pose.x, mcl_pose.y, theta_rad,
            ref.poses[0].x, ref.poses[0].y, ref.poses[0].theta,
            ref.v_ref[0], ref.omega_ref[0]);

        v_cmd = std::clamp(ltv_out.v, -tunables::mpc_v_max, tunables::mpc_v_max);
        omega_cmd = std::clamp(ltv_out.omega, -tunables::mpc_w_max, tunables::mpc_w_max);
        solver_status_msg = "LTV_OK";
#elif USE_TRAJ_MPC
        double v_left_actual = motorRpmToVelocity(hal::left_drive.get_actual_velocity());
        double v_right_actual = motorRpmToVelocity(hal::right_drive.get_actual_velocity());

        MpcState mpc_state = {
            mcl_pose.x, mcl_pose.y, theta_rad,
            (v_left_actual + v_right_actual) / 2.0,
            (v_right_actual - v_left_actual) / (hal::TRACK_WIDTH_IN)
        };
        packParameters(params.data(), mpc_state, ref);

        if (u.size() >= 4) {
            for (int i = 0; i < static_cast<int>(u.size()) - 2; i++) u[i] = u[i + 2];
            u[u.size()-2] = u[u.size()-4];
            u[u.size()-1] = u[u.size()-3];
        }

        if (!allFinite(params.data(), params.size())) {
            snprintf(mpc_status, sizeof(mpc_status), "TRAJ:PARAM_BAD");
            solver_status_msg = "NonFiniteParams";
            v_cmd = omega_cmd = 0.0;
            set_adrc_targets(0, 0);
            pros::Task::delay_until(&now, 20);
            continue;
        }
        if (!allFinite(u.data(), u.size())) {
            snprintf(mpc_status, sizeof(mpc_status), "TRAJ:U_BAD");
            solver_status_msg = "NonFiniteWarm";
            std::fill(u.begin(), u.end(), 0.0);
            v_cmd = omega_cmd = 0.0;
            set_adrc_targets(0, 0);
            pros::Task::delay_until(&now, 20);
            continue;
        }

        auto status = mpc_solve(cache, u.data(), params.data(), nullptr, nullptr);
        solver_status_msg = mpc_status_to_string(status.exit_status);

        if (isFatalSolverError(status.exit_status)) {
            fatal_count++;
            snprintf(mpc_status, sizeof(mpc_status), "TRAJ:FATAL_%d", fatal_count);
            v_cmd = omega_cmd = 0.0;
            set_adrc_targets(0, 0);
            std::fill(u.begin(), u.end(), 0.0);
            pros::Task::delay_until(&now, 20);
            continue;
        }
        fatal_count = 0;
        setMpcStatus("RUNNING", solver_status_msg);

        solverToSpeeds(u, v_cmd, omega_cmd);
#else
        // Lightweight closed-loop tracker that avoids the generated solver path.
        // Position errors are expressed in the robot frame so forward/lateral
        // corrections act in intuitive directions.
        double dx = ref.poses[0].x - mcl_pose.x;
        double dy = ref.poses[0].y - mcl_pose.y;
        double cos_th = std::cos(theta_rad);
        double sin_th = std::sin(theta_rad);
        double e_x =  cos_th * dx + sin_th * dy;
        double e_y = -sin_th * dx + cos_th * dy;
        double e_theta = ref.poses[0].theta - theta_rad;
        while (e_theta > M_PI) e_theta -= 2.0 * M_PI;
        while (e_theta < -M_PI) e_theta += 2.0 * M_PI;

        constexpr double k_x = 2.0;
        constexpr double k_y = 5.0;
        constexpr double k_theta = 3.0;
        double v_ff = ref.v_ref[0];
        double omega_ff = ref.omega_ref[0];
        v_cmd = v_ff + k_x * e_x;
        omega_cmd = omega_ff + k_y * e_y + k_theta * e_theta;

        v_cmd = std::clamp(v_cmd, -tunables::mpc_v_max, tunables::mpc_v_max);
        omega_cmd = std::clamp(omega_cmd, -tunables::mpc_w_max, tunables::mpc_w_max);
#endif

        current_mpc_log.actual_x = mcl_pose.x;
        current_mpc_log.actual_y = mcl_pose.y;
        current_mpc_log.actual_theta = theta_rad;
        current_mpc_log.target_x = ref.poses[0].x;
        current_mpc_log.target_y = ref.poses[0].y;
        current_mpc_log.target_theta = ref.poses[0].theta;
        current_mpc_log.cmd_v = v_cmd;
        current_mpc_log.cmd_omega = omega_cmd;
        current_mpc_log.target_v = ref.v_ref[0];
        current_mpc_log.target_omega = ref.omega_ref[0];

        double v_left_cmd  = v_cmd - omega_cmd * hal::TRACK_WIDTH_IN / 2.0;
        double v_right_cmd = v_cmd + omega_cmd * hal::TRACK_WIDTH_IN / 2.0;

        set_adrc_targets(v_left_cmd, v_right_cmd);
        pros::Task::delay_until(&now, 20);
    }
    
    snprintf(mpc_status, sizeof(mpc_status), "FINISHED");
    std::printf("[MPC Traj] Task Finished\n");
    stop_adrc_task();
    hal::left_drive.move_voltage(0);
    hal::right_drive.move_voltage(0);
#if USE_TRAJ_MPC && ACTIVE_MPC_STACK != 10
    mpc_free(cache);
#endif
    is_running = false;
}

void followTrajectoryAsync(const std::vector<TrajectoryPoint>& trajectory) {
    if (is_running.load()) stopPath();
    uint32_t now = pros::millis();
    while (is_running.load()) pros::Task::delay_until(&now, 10);
    if (mpc_task_ptr != nullptr) {
        delete mpc_task_ptr;
        mpc_task_ptr = nullptr;
    }

    is_running = true;
    should_stop = false;

    auto* args = new std::vector<TrajectoryPoint>(trajectory);
    mpc_task_ptr = new pros::Task(mpcTrajectoryTask, args, TASK_PRIORITY_DEFAULT - 1, 32768, "MPC Traj");
}

} // namespace control
