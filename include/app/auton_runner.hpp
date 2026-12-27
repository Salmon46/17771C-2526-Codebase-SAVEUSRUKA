#pragma once
#include <string>
#include <vector>
#include <unordered_map>
#include "control/mpc_runner.hpp"

namespace app {

struct ActionStep {
    double t_offset;
    std::unordered_map<std::string, std::string> changes;
};

class AutonRunner {
public:
    static void executeRoutine(const std::string& manifest_path);

private:
    static void parseCsvToPath(const std::string& csv_data, std::vector<control::TrajectoryPoint>& path);
    static void parseActionJson(const std::string& json_data, std::vector<ActionStep>& steps);
    static void applyStateChanges(const std::unordered_map<std::string, std::string>& changes);
};

} // namespace app
