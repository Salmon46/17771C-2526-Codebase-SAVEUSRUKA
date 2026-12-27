#pragma once
#include <vector>
#include <cstdint>
#include <cmath>
#include "lemlib/pose.hpp"
#include "pros/distance.hpp"
#include "pros/rtos.hpp"

namespace mcl_core {

constexpr int PARTICLE_COUNT = 500;
constexpr float SENSOR_SIGMA_INCHES = 3.0f; // Standard deviation for Gaussian sensor scoring


struct Pose3D {
    float x;
    float y;
    float z;
};

struct SensorConfig {
    uint8_t port;
    Pose3D offset;
    float yaw;
    float pitch;
};

struct Particle {
    float x;
    float y;
    float theta; // degrees
    float weight;
};

class DistanceSensorInfo {
public:
    explicit DistanceSensorInfo(const SensorConfig& config);
    
    // Reads from pros::Distance, converts millimeters / 25.4 into inches.
    float getDistanceInches() const;
    
    // Ray marches against the 3D voxel likelihood map to compute a particle weight modifier
    float rayMarchLikelihood(const Particle& p, const uint8_t* voxelMap, int dim_x, int dim_y, int dim_z, float measured_dist_in) const;

private:
    SensorConfig cfg;
};

class ParticleFilter {
public:
    explicit ParticleFilter(const std::vector<SensorConfig>& sensor_configs);
    
    void init(float x, float y, float theta);
    
    // Updates internal particles based on odometry delta (local frame dx/dy)
    void predict(float local_dx_in, float local_dy_in, float delta_theta_deg);
    
    // Triggers all configured distance sensors and updates particle weights, followed by normalization
    void update(const uint8_t* voxelMap, int dim_x, int dim_y, int dim_z);
    
    // Executes Stochastic Universal Sampling to eliminate low-weight particles
    void resample();
    
    // Averages particles to output the fused tracking position
    lemlib::Pose getFusedPose() const;

    bool isInitialized() const { return initialized; }

private:
    std::vector<DistanceSensorInfo> sensors;
    Particle particles[PARTICLE_COUNT];
    bool initialized{false};
    mutable pros::Mutex sync_mutex;
};

} // namespace mcl_core
