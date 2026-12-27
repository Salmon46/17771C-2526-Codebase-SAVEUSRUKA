#include "estimation/mcl_core.hpp"
#include "pros/error.h"
#include <random>
#include <algorithm>

namespace mcl_core {

// Deterministic seed for particle stability testing
static std::mt19937 rng(42);

DistanceSensorInfo::DistanceSensorInfo(const SensorConfig& config) : cfg(config) {}

float DistanceSensorInfo::getDistanceInches() const {
    if (cfg.port == 0) return -1.0f; // not connected
    pros::Distance sensor(cfg.port);
    int32_t mm = sensor.get();
    // PROS distance returns 0, PROS_ERR, or large numbers on timeout
    if (mm == PROS_ERR || mm <= 0 || mm > 2000) return -1.0f;
    return static_cast<float>(mm) / 25.4f;
}

float DistanceSensorInfo::rayMarchLikelihood(const Particle& p, const uint8_t* voxelMap, int dim_x, int dim_y, int dim_z, float measured_dist_in) const {
    if (measured_dist_in < 0.0f) return 1.0f; // Invalid/Timeout read. Return neutral weight.
    
    // Transform sensor offset against the particle's global heading
    // cw_zero_forward convention: 0 deg = +Y, 90 deg = +X
    float rad_theta = p.theta * (M_PI / 180.0f);
    float s = std::sin(rad_theta);
    float c = std::cos(rad_theta);
    
    // Origin of the ray
    // local x is Right, local y is Forward
    float world_x = p.x + (cfg.offset.x * c + cfg.offset.y * s);
    float world_y = p.y + (-cfg.offset.x * s + cfg.offset.y * c);
    float world_z = cfg.offset.z; // Particle is on the ground (Z=0)
    
    // Direction of the ray
    float rad_yaw = (p.theta + cfg.yaw) * (M_PI / 180.0f);
    float s_yaw = std::sin(rad_yaw);
    float c_yaw = std::cos(rad_yaw);
    float rad_pitch = cfg.pitch * (M_PI / 180.0f);
    
    // Ray marches along (dx, dy, dz)
    float dx = s_yaw * std::cos(rad_pitch);
    float dy = c_yaw * std::cos(rad_pitch);
    float dz = std::sin(rad_pitch);
    
    // Ray march against voxel field (step size: 1 inch)
    float expected_dist = 200.0f; // Default far
    for (float t = 0.0f; t < 120.0f; t += 1.0f) {
        // Center the 0,0 map origin mapping to our 144x144 array
        int vx = static_cast<int>(world_x + dx * t + (dim_x / 2)); 
        int vy = static_cast<int>(world_y + dy * t + (dim_y / 2));
        int vz = static_cast<int>(world_z + dz * t);
        
        if (vx >= 0 && vx < dim_x && vy >= 0 && vy < dim_y && vz >= 0 && vz < dim_z) {
            uint8_t likelihood = voxelMap[vz * (dim_x * dim_y) + vy * dim_x + vx];
            // Likelihood is 0 at obstacles
            if (likelihood == 0) {
                expected_dist = t;
                break;
            }
        } else {
            // Hit bounding box of the field
            expected_dist = t;
            break;
        }
    }
    
    float error = std::abs(expected_dist - measured_dist_in);
    
    // Standard deviation for our distance readings
    return std::exp(-(error * error) / (2.0f * SENSOR_SIGMA_INCHES * SENSOR_SIGMA_INCHES));
}

ParticleFilter::ParticleFilter(const std::vector<SensorConfig>& sensor_configs) {
    for (const auto& sc : sensor_configs) {
        sensors.emplace_back(sc);
    }
}

void ParticleFilter::init(float x, float y, float theta) {
    sync_mutex.take();
    std::uniform_real_distribution<float> dist_xy(-2.0f, 2.0f);
    std::uniform_real_distribution<float> dist_th(-5.0f, 5.0f);
    
    for (int i = 0; i < PARTICLE_COUNT; ++i) {
        particles[i].x = x + dist_xy(rng);
        particles[i].y = y + dist_xy(rng);
        particles[i].theta = theta + dist_th(rng);
        particles[i].weight = 1.0f / PARTICLE_COUNT;
    }
    initialized = true;
    sync_mutex.give();
}

void ParticleFilter::predict(float local_dx_in, float local_dy_in, float delta_theta_deg) {
    sync_mutex.take();
    if (!initialized) {
        sync_mutex.give();
        return;
    }
    
    std::normal_distribution<float> noise_xy(0.0f, 0.15f);
    std::normal_distribution<float> noise_th(0.0f, 0.5f);
    
    for (int i = 0; i < PARTICLE_COUNT; ++i) {
        float rad = particles[i].theta * (M_PI / 180.0f);
        float s = std::sin(rad);
        float c = std::cos(rad);
        
        // Convert local chassis deltas back to global movement, considering the particle's unique bearing
        particles[i].x += (local_dx_in * c + local_dy_in * s) + noise_xy(rng);
        particles[i].y += (-local_dx_in * s + local_dy_in * c) + noise_xy(rng);
        particles[i].theta += delta_theta_deg + noise_th(rng);
        
        // Wrap
        while (particles[i].theta >= 360.0f) particles[i].theta -= 360.0f;
        while (particles[i].theta < 0.0f) particles[i].theta += 360.0f;
    }
    sync_mutex.give();
}

void ParticleFilter::update(const uint8_t* voxelMap, int dim_x, int dim_y, int dim_z) {
    if (!initialized || sensors.empty()) return;

    // Acquire sensor readings once outside the lock and particle loop
    std::vector<float> measured_dists;
    measured_dists.reserve(sensors.size());
    for (const auto& sensor : sensors) {
        measured_dists.push_back(sensor.getDistanceInches());
    }
    
    sync_mutex.take();
    float total_weight = 0.0f;
    for (int i = 0; i < PARTICLE_COUNT; ++i) {
        float p_weight = 1.0f;
        for (size_t s_idx = 0; s_idx < sensors.size(); ++s_idx) {
            p_weight *= sensors[s_idx].rayMarchLikelihood(particles[i], voxelMap, dim_x, dim_y, dim_z, measured_dists[s_idx]);
        }
        particles[i].weight *= p_weight;
        total_weight += particles[i].weight;
    }
    
    // Normalize weights
    if (total_weight > 0.0001f) {
        for (int i = 0; i < PARTICLE_COUNT; ++i) {
            particles[i].weight /= total_weight;
        }
    } else {
        // Kidnapped or lost track completely. Revert to uniform.
        for (int i = 0; i < PARTICLE_COUNT; ++i) {
            particles[i].weight = 1.0f / PARTICLE_COUNT;
        }
    }
    sync_mutex.give();
}

void ParticleFilter::resample() {
    sync_mutex.take();
    if (!initialized) {
        sync_mutex.give();
        return;
    }
    Particle new_particles[PARTICLE_COUNT];
    
    // Stochastic Universal Sampling (O(N) vs standard resampling O(N log N))
    std::uniform_real_distribution<float> dist(0.0f, 1.0f / PARTICLE_COUNT);
    float r = dist(rng);
    float c = particles[0].weight;
    int i = 0;
    
    for (int m = 0; m < PARTICLE_COUNT; ++m) {
        float U = r + m * (1.0f / PARTICLE_COUNT);
        while (U > c && i < PARTICLE_COUNT - 1) {
            i++;
            c += particles[i].weight;
        }
        i = std::min(i, PARTICLE_COUNT - 1); // Float drift guard
        new_particles[m] = particles[i];
        new_particles[m].weight = 1.0f / PARTICLE_COUNT; // Equa-distribute weights for next step
    }
    
    for (int m = 0; m < PARTICLE_COUNT; ++m) {
        particles[m] = new_particles[m];
    }
    sync_mutex.give();
}

lemlib::Pose ParticleFilter::getFusedPose() const {
    sync_mutex.take();
    if (!initialized) {
        sync_mutex.give();
        return lemlib::Pose(0, 0, 0);
    }
    
    float x = 0.0f;
    float y = 0.0f;
    float sum_sin = 0.0f;
    float sum_cos = 0.0f;
    
    for (int i = 0; i < PARTICLE_COUNT; ++i) {
        x += particles[i].x * particles[i].weight;
        y += particles[i].y * particles[i].weight;
        float rad = particles[i].theta * (M_PI / 180.0f);
        sum_sin += std::sin(rad) * particles[i].weight;
        sum_cos += std::cos(rad) * particles[i].weight;
    }
    
    float avg_theta = std::atan2(sum_sin, sum_cos) * (180.0f / M_PI);
    if (avg_theta < 0.0f) avg_theta += 360.0f;
    
    sync_mutex.give();
    return lemlib::Pose(x, y, avg_theta);
}

} // namespace mcl_core
