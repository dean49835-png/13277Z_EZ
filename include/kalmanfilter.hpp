#pragma once

#include "api.h"
#include "EZ-Template/api.hpp"
#include <atomic>

enum Alignment {
    CUSTOM_POSITION,
    FIELD_CENTERED
};

class DriftChassis;

namespace KalmanFilter {

using ::Alignment;
using ::CUSTOM_POSITION;
using ::FIELD_CENTERED;

struct Sensors {
    pros::Distance* device;
    float offset;
    float lateral = 0.0f;
};

struct CardinalDistanceConfig {
    Sensors front;
    Sensors back;
    Sensors left;
    Sensors right;
    float field_width = 144.0f;
    float field_length = 144.0f;
    float max_angle_deg = 32.0f;
    float tolerance_in = 2.5f;
    float single_sensor_max_err = 3.5f;
    float kidnap_threshold = 4.5f;
    float correction_blend = 0.18f;
    float field_min_x = 0.0f;
    float field_min_y = 0.0f;
    float wall_margin = 2.0f;
    float max_turn_rate_dps = 90.0f;
    int min_confidence = 10;
    int kidnap_confirm_ticks = 6;
};

class Localization {
private:
    struct SensorFilter {
        float buf[3] = {-1.0f, -1.0f, -1.0f};
        int count = 0;
        int invalid_streak = 0;
        float last_dist = -1.0f;
        float last_expected = -1.0f;
        float prev_raw = -1.0f;
        int stable_streak = 0;
        int static_streak = 0;
        bool obstacle_latched = false;

        void reset() {
            count = 0;
            invalid_streak = 0;
            last_dist = -1.0f;
            last_expected = -1.0f;
            prev_raw = -1.0f;
            stable_streak = 0;
            static_streak = 0;
            obstacle_latched = false;
            buf[0] = buf[1] = buf[2] = -1.0f;
        }

        void reset_tracking() {
            last_dist = -1.0f;
            last_expected = -1.0f;
            stable_streak = 0;
            static_streak = 0;
            obstacle_latched = false;
        }

        float update(float val) {
            if (val < 0.0f) {
                invalid_streak++;
                if (invalid_streak >= 3) {
                    count = 0;
                }
                prev_raw = -1.0f;
                last_dist = -1.0f;
                last_expected = -1.0f;
                stable_streak = 0;
                static_streak = 0;
                return -1.0f;
            }
            invalid_streak = 0;
            buf[2] = buf[1];
            buf[1] = buf[0];
            buf[0] = val;
            if (count < 3) count++;
            float filtered = val;
            if (count == 2) {
                filtered = (buf[0] + buf[1]) * 0.5f;
            } else if (count >= 3) {
                float a = buf[0], b = buf[1], c = buf[2];
                if ((a <= b && b <= c) || (c <= b && b <= a)) filtered = b;
                else if ((b <= a && a <= c) || (c <= a && a <= b)) filtered = a;
                else filtered = c;
            }
            if (prev_raw >= 0.0f && (filtered - prev_raw) <= 0.35f && (filtered - prev_raw) >= -0.35f) {
                if (static_streak < 50) static_streak++;
            } else {
                static_streak = (prev_raw < 0.0f) ? 1 : 0;
            }
            prev_raw = filtered;
            return filtered;
        }
    };

    DriftChassis* chassis;
    CardinalDistanceConfig config;
    pros::Task* localization = nullptr;
    std::atomic<bool> is_running{false};
    std::atomic<Alignment> alignment_mode{CUSTOM_POSITION};
    std::atomic<bool> initial_x_locked{false};
    std::atomic<bool> initial_y_locked{false};
    pros::Mutex cycle_mutex;

    float ekf_x = 0.0f;
    float ekf_y = 0.0f;
    float ekf_theta = 0.0f;
    float P[3][3] = {
        {25.0f, 0.0f, 0.0f},
        {0.0f, 25.0f, 0.0f},
        {0.0f, 0.0f, 0.0002f}
    };

    float prev_x = 0.0f;
    float prev_y = 0.0f;
    float prev_heading = 0.0f;
    uint32_t prev_time = 0;
    bool has_prev = false;
    float filt_vx = 0.0f;
    float filt_vy = 0.0f;
    float filt_omega = 0.0f;
    int kidnap_ticks_x = 0;
    int kidnap_ticks_y = 0;
    int uncommanded_motion_ticks = 0;
    uint32_t last_kidnap_ms[2] = {0, 0};

    SensorFilter filter_front;
    SensorFilter filter_back;
    SensorFilter filter_left;
    SensorFilter filter_right;

    void init_covariance(float pos_var, float theta_var);
    void predict(float dx_odom, float dy_odom, float dtheta_rad, float dt);
    void apply_scalar_update(const float H[3], float innovation, float R, const float max_step[3], bool clamp_steps);

    static void task_trampoline(void* context);
    void update_cycle();

public:
    Localization(DriftChassis* chassis_ref, const CardinalDistanceConfig& conf);
    void start_task();
    void stop_task();
    void update();
    void set_alignment(Alignment mode);
    Alignment get_alignment() const;
    void request_initial_lock();
    void reset_pose(float x, float y, float theta);
};

}
