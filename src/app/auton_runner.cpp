#include "app/auton_runner.hpp"
#include "app/auton_assets.hpp"
#include "control/mpc_runner.hpp"
#include "subsystems/intake.hpp"
#include "subsystems/pneumatics.hpp"
#include "estimation/localization.hpp"
#include "pros/misc.hpp"
#include "pros/rtos.hpp"
#include "rapidjson/document.h"
#include <algorithm>
#include <cstdlib>
#include <iostream>

namespace app {
char auton_runner_status[64] = "IDLE";

namespace {
bool shouldAbortRoutine() {
    return pros::competition::is_disabled() || !pros::competition::is_autonomous();
}

const asset* find_auton_asset(const std::string& key) {
    auto it = app::auton_assets.find(key);
    if (it != app::auton_assets.end()) {
        return &(it->second);
    }
    return nullptr;
}

bool loadManifestDocument(const std::string& manifest_path, rapidjson::Document& manifest, std::string& folder) {
    const asset* manifest_asset = find_auton_asset(manifest_path);
    if (!manifest_asset) {
        std::cout << "Manifest not found in embedded assets: " << manifest_path << std::endl;
        return false;
    }

    const auto& asset_info = *manifest_asset;
    std::string manifest_data(reinterpret_cast<const char*>(asset_info.buf), asset_info.size);

    manifest.Parse(manifest_data.c_str());
    if (manifest.HasParseError() || !manifest.IsObject()) {
        std::cout << "JSON Parse Error for: " << manifest_path << std::endl;
        return false;
    }

    size_t last_slash = manifest_path.find_last_of('/');
    folder = (last_slash != std::string::npos) ? manifest_path.substr(0, last_slash + 1) : "";
    return true;
}
} // namespace

void AutonRunner::parseCsvToPath(const std::string& csv_data, std::vector<control::TrajectoryPoint>& path) {
    const char* cursor = csv_data.c_str();
    const char* end = cursor + csv_data.size();
    std::size_t line_number = 1;

    path.reserve(path.size() + static_cast<std::size_t>(std::count(csv_data.begin(), csv_data.end(), '\n')));

    while (cursor < end && *cursor != '\n') {
        ++cursor;
    }
    if (cursor < end && *cursor == '\n') {
        ++cursor;
        ++line_number;
    }

    while (cursor < end) {
        while (cursor < end && (*cursor == '\n' || *cursor == '\r')) {
            if (*cursor == '\n') {
                ++line_number;
            }
            ++cursor;
        }
        if (cursor >= end) {
            break;
        }

        control::TrajectoryPoint p{};
        double fields[7] = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
        bool row_ok = true;
        int column_count = 0;

        for (int field = 0; field < 7; ++field) {
            char* next = nullptr;
            fields[field] = std::strtod(cursor, &next);
            if (next == cursor) {
                row_ok = false;
                break;
            }

            ++column_count;
            cursor = next;

            while (cursor < end && (*cursor == ' ' || *cursor == '\t')) {
                ++cursor;
            }

            if (field < 6) {
                if (cursor >= end || *cursor != ',') {
                    row_ok = false;
                    break;
                }
                ++cursor;
            }
        }

        while (cursor < end && *cursor != '\n') {
            if (*cursor != '\r' && *cursor != ' ' && *cursor != '\t') {
                row_ok = false;
            }
            ++cursor;
        }
        if (cursor < end && *cursor == '\n') {
            ++cursor;
            ++line_number;
        }

#if MPC_STRICT_TRAJECTORY_CSV_VALIDATION
        if (!row_ok || column_count != 7) {
            std::cout << "Skipping malformed trajectory row " << line_number
                      << " with " << column_count << " parsed columns" << std::endl;
            continue;
        }
#endif

        p.t = fields[0];
        p.x = fields[1];
        p.y = fields[2];
        p.theta = fields[3];
        p.v = fields[4];
        p.omega = fields[5];
        p.curvature = fields[6];
        path.push_back(p);
    }
}

void AutonRunner::parseActionJson(const std::string& json_data, std::vector<ActionStep>& steps) {
    rapidjson::Document doc;
    doc.Parse(json_data.c_str());
    if (doc.HasParseError() || !doc.IsObject()) return;
    
    if (doc.HasMember("steps") && doc["steps"].IsArray()) {
        const auto& steps_arr = doc["steps"].GetArray();
        for (rapidjson::SizeType i = 0; i < steps_arr.Size(); i++) {
            if (!steps_arr[i].IsObject()) {
                continue;
            }
            const auto& step_obj = steps_arr[i].GetObject();
            ActionStep step;
            if (step_obj.HasMember("t_offset") && step_obj["t_offset"].IsNumber()) {
                step.t_offset = step_obj["t_offset"].GetDouble();
            }
            if (step_obj.HasMember("changes") && step_obj["changes"].IsObject()) {
                for (auto m = step_obj["changes"].MemberBegin(); m != step_obj["changes"].MemberEnd(); ++m) {
                    if (!m->name.IsString() || !m->value.IsString()) {
                        continue;
                    }
                    step.changes[m->name.GetString()] = m->value.GetString();
                }
            }
            steps.push_back(step);
        }
    }
}

void AutonRunner::applyStateChanges(const std::unordered_map<std::string, std::string>& changes) {
    for (const auto& pair : changes) {
        const std::string& sys = pair.first;
        const std::string& state = pair.second;
        
        if (sys == "Intake") {
            if (state == "IDLE") subsystem::intake.setState(subsystem::IntakeState::IDLE);
            else if (state == "HOLDING") subsystem::intake.setState(subsystem::IntakeState::HOLDING);
            else if (state == "SCORING") subsystem::intake.setState(subsystem::IntakeState::SCORING);
            else if (state == "REVERSING") subsystem::intake.setState(subsystem::IntakeState::REVERSING);
            else if (state == "MIDDLESCORING") subsystem::intake.setState(subsystem::IntakeState::MIDDLESCORING);
        } else if (sys == "Wing") {
            subsystem::wing.set(state == "EXTENDED" || state == "SCORING");
        } else if (sys == "Tongue") {
            subsystem::tongue.set(state == "EXTENDED" || state == "SCORING"); 
        } else if (sys == "Descore") {
            subsystem::descore.set(state == "EXTENDED" || state == "SCORING");
        }
    }
}

void AutonRunner::executeRoutine(const std::string& manifest_path) {
    snprintf(auton_runner_status, sizeof(auton_runner_status), "LOADING");
    std::printf("[Auton Runner] Loading routine: %s\n", manifest_path.c_str());

    rapidjson::Document manifest;
    std::string folder;
    if (!loadManifestDocument(manifest_path, manifest, folder)) {
        snprintf(auton_runner_status, sizeof(auton_runner_status), "FAILED_TO_LOAD:%s", manifest_path.c_str());
        std::printf("[Auton Runner Error] Failed to load manifest: %s\n", manifest_path.c_str());
        return;
    }

    if (!manifest.HasMember("order") || !manifest["order"].IsArray()) {
        snprintf(auton_runner_status, sizeof(auton_runner_status), "NO_ORDER");
        return;
    }

    const auto& order = manifest["order"].GetArray();
    snprintf(auton_runner_status, sizeof(auton_runner_status), "EXECUTING");
    std::printf("[Auton Runner] Executing routine: %s\n", manifest_path.c_str());
    
    // Initialize localization pose to match the start of the trajectory
    bool localization_initialized = false;
    for (const auto& item : order) {
        if (!item.IsObject()) continue;
        if (!item.HasMember("kind") || !item["kind"].IsString()) continue;
        std::string kind = item["kind"].GetString();
        if (kind == "motion" && item.HasMember("file") && item["file"].IsString()) {
            std::vector<control::TrajectoryPoint> init_path;
            std::string full_path = folder + item["file"].GetString();
            const asset* motion_asset = find_auton_asset(full_path);
            if (motion_asset) {
                std::string csv_data(reinterpret_cast<const char*>(motion_asset->buf), motion_asset->size);
                parseCsvToPath(csv_data, init_path);
            }
            if (!init_path.empty()) {
                auto pt = init_path[0];
                double theta_deg = pt.theta * (180.0 / 3.14159265358979323846);
                estimation::setRobotPose(pt.x, pt.y, theta_deg);
                localization_initialized = true;
                break;
            }
        }
    }

    if (!localization_initialized) {
        snprintf(auton_runner_status, sizeof(auton_runner_status), "NO_START_POSE");
        return;
    }

    if (manifest.HasMember("start_state") && manifest["start_state"].IsObject()) {
        std::unordered_map<std::string, std::string> initial_changes;
        for (auto m = manifest["start_state"].MemberBegin(); m != manifest["start_state"].MemberEnd(); ++m) {
            if (m->name.IsString() && m->value.IsString()) {
                initial_changes[m->name.GetString()] = m->value.GetString();
            }
        }
        applyStateChanges(initial_changes);
    }

    for (rapidjson::SizeType segment_idx = 0; segment_idx < order.Size(); ++segment_idx) {
        if (shouldAbortRoutine()) {
            control::stopPath();
            snprintf(auton_runner_status, sizeof(auton_runner_status), "ABORTED");
            return;
        }

        const auto& item = order[segment_idx];
        if (!item.IsObject()) {
            continue;
        }

        if (!item.HasMember("kind") || !item["kind"].IsString()) {
            continue;
        }
        std::string kind = item["kind"].GetString();
        std::string file = (item.HasMember("file") && item["file"].IsString()) ? item["file"].GetString() : "";

        if (kind == "motion") {
            std::vector<control::TrajectoryPoint> motion_path;
            std::string full_path = folder + file;
            const asset* motion_asset = find_auton_asset(full_path);
            if (motion_asset) {
                std::string csv_data(reinterpret_cast<const char*>(motion_asset->buf), motion_asset->size);
                parseCsvToPath(csv_data, motion_path);
            }
            if (motion_path.empty()) {
                std::cout << "Skipping empty motion segment" << std::endl;
                snprintf(auton_runner_status, sizeof(auton_runner_status), "SKIP_EMPTY_PATH");
                continue;
            }
            snprintf(auton_runner_status, sizeof(auton_runner_status), "MOTION:%u", static_cast<unsigned>(segment_idx));
            std::printf("[Auton Runner] Starting motion segment %u: %s\n", (unsigned)segment_idx, file.c_str());
            control::followTrajectoryAsync(motion_path);
            
            while (!control::isPathDone()) {
                if (shouldAbortRoutine()) {
                    control::stopPath();
                    while (!control::isPathDone()) {
                        pros::delay(20);
                    }
                    snprintf(auton_runner_status, sizeof(auton_runner_status), "ABORTED");
                    return;
                }
                pros::delay(20);
            }
        } else if (kind == "delay") {
            snprintf(auton_runner_status, sizeof(auton_runner_status), "DELAY:%u", static_cast<unsigned>(segment_idx));
            double delay_duration = (item.HasMember("duration") && item["duration"].IsNumber())
                ? item["duration"].GetDouble()
                : 0.0;
            std::printf("[Auton Runner] Starting delay segment %u: %.2fs\n", (unsigned)segment_idx, delay_duration);
            std::vector<ActionStep> delay_steps;
            std::string full_path = folder + file;
            const asset* action_asset = find_auton_asset(full_path);
            if (action_asset) {
                std::string action_data(reinterpret_cast<const char*>(action_asset->buf), action_asset->size);
                parseActionJson(action_data, delay_steps);
            }
            uint32_t start_time = pros::millis();
            double duration_ms = delay_duration * 1000.0;
            
            size_t step_idx = 0;
            const auto& steps = delay_steps;
            
            while ((pros::millis() - start_time) < duration_ms) {
                if (shouldAbortRoutine()) {
                    snprintf(auton_runner_status, sizeof(auton_runner_status), "ABORTED");
                    return;
                }
                double elapsed_s = (pros::millis() - start_time) / 1000.0;
                
                while (step_idx < steps.size() && steps[step_idx].t_offset <= elapsed_s) {
                    applyStateChanges(steps[step_idx].changes);
                    step_idx++;
                }
                
                pros::delay(20);
            }

            if (shouldAbortRoutine()) {
                snprintf(auton_runner_status, sizeof(auton_runner_status), "ABORTED");
                return;
            }

            while (step_idx < steps.size()) {
                applyStateChanges(steps[step_idx].changes);
                step_idx++;
            }
        }
    }

    snprintf(auton_runner_status, sizeof(auton_runner_status), "DONE");
    std::printf("[Auton Runner] Routine Completed Successfully\n");
}

} // namespace app
