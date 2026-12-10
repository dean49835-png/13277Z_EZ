#pragma once

#include "api.h"
#include "EZ-Template/api.hpp"
#include <atomic>

struct AdaptivePPConfig {
    double min_lookahead_in = 9.5;
    double max_lookahead_in = 14.5;
    double base_lookahead_in = 10.5;
    double default_lookahead_in = 11.0;

    double velocity_gain = 0.095;
    double speed_floor_gain = 0.06;
    double omega_damping_gain = 0.005;
    double heading_err_damping_gain = 0.008;

    double max_expand_per_tick = 0.04;
    double max_contract_per_tick = 0.06;
    double write_deadband_in = 0.15;

    bool adapt_boomerang = false;
    double min_boomerang_dist_in = 8.0;
    double max_boomerang_dist_in = 16.0;
    double default_boomerang_dist_in = 16.0;
    double min_dlead = 0.45;
    double max_dlead = 0.65;
    double default_dlead = 0.60;

    bool adapt_turn_bias = false;
    double min_turn_bias = 0.80;
    double max_turn_bias = 0.95;
    double default_turn_bias = 0.85;
};

class AdaptivePP {
private:
    ez::Drive* chassis;
    AdaptivePPConfig config;
    pros::Task* supervisor_task = nullptr;
    std::atomic<bool> is_running{false};
    std::atomic<bool> enabled{true};
    mutable pros::Mutex state_mutex;

    std::atomic<double> current_lookahead{11.0};
    std::atomic<double> filtered_speed{0.0};
    std::atomic<double> filtered_omega{0.0};

    double saved_lookahead = 11.0;
    double saved_boomerang_dist = 16.0;
    double saved_dlead = 0.60;
    double saved_turn_bias = 0.85;
    bool has_saved_settings = false;

    double last_written_lookahead = 11.0;
    double last_written_boomerang_dist = 16.0;
    double last_written_dlead = 0.60;
    double last_written_turn_bias = 0.85;

    double cur_boomerang_dist = 16.0;
    double cur_dlead = 0.60;
    double cur_turn_bias = 0.85;
    double prev_x = 0.0;
    double prev_y = 0.0;
    double prev_theta = 0.0;
    uint32_t prev_time_ms = 0;
    bool has_prev = false;
    bool was_active = false;
    int idle_ticks = 0;

    static void task_trampoline(void* context);
    void update_cycle();
    void capture_saved_from_chassis();
    void restore_defaults(const AdaptivePPConfig& cfg);

public:
    AdaptivePP(ez::Drive* chassis_ref, const AdaptivePPConfig& cfg = AdaptivePPConfig{});
    void start_task();
    void stop_task();
    void set_enabled(bool en);
    bool is_enabled() const;
    void set_config(const AdaptivePPConfig& cfg);
    AdaptivePPConfig get_config() const;
    double get_current_lookahead() const;
    double get_filtered_speed() const;
    double get_filtered_omega() const;
    void reset();
    void on_motion_end();
};

extern AdaptivePP adaptivePP;
