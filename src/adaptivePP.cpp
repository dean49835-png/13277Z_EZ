#include "adaptivePP.hpp"
#include "main.h"
#include <algorithm>
#include <cmath>

namespace {

class MutexGuard {
    pros::Mutex& mtx;
public:
    explicit MutexGuard(pros::Mutex& m) : mtx(m) { mtx.take(TIMEOUT_MAX); }
    ~MutexGuard() { mtx.give(); }
    MutexGuard(const MutexGuard&) = delete;
    MutexGuard& operator=(const MutexGuard&) = delete;
};

double finite_or(double val, double fallback)
{
    return std::isfinite(val) ? val : fallback;
}

AdaptivePPConfig sanitize_config(AdaptivePPConfig cfg)
{
    const AdaptivePPConfig def{};
    cfg.min_lookahead_in = std::clamp(finite_or(cfg.min_lookahead_in, def.min_lookahead_in), 2.0, 25.0);
    cfg.max_lookahead_in = std::clamp(finite_or(cfg.max_lookahead_in, def.max_lookahead_in), cfg.min_lookahead_in, 30.0);
    cfg.base_lookahead_in = std::clamp(finite_or(cfg.base_lookahead_in, def.base_lookahead_in), cfg.min_lookahead_in, cfg.max_lookahead_in);
    cfg.default_lookahead_in = std::clamp(finite_or(cfg.default_lookahead_in, def.default_lookahead_in), cfg.min_lookahead_in, cfg.max_lookahead_in);

    cfg.velocity_gain = std::max(0.0, finite_or(cfg.velocity_gain, def.velocity_gain));
    cfg.speed_floor_gain = std::max(0.0, finite_or(cfg.speed_floor_gain, def.speed_floor_gain));
    cfg.omega_damping_gain = std::max(0.0, finite_or(cfg.omega_damping_gain, def.omega_damping_gain));
    cfg.heading_err_damping_gain = std::max(0.0, finite_or(cfg.heading_err_damping_gain, def.heading_err_damping_gain));

    cfg.max_expand_per_tick = std::max(0.0, finite_or(cfg.max_expand_per_tick, def.max_expand_per_tick));
    cfg.max_contract_per_tick = std::max(0.0, finite_or(cfg.max_contract_per_tick, def.max_contract_per_tick));
    cfg.write_deadband_in = std::max(0.0, finite_or(cfg.write_deadband_in, def.write_deadband_in));

    cfg.min_boomerang_dist_in = std::max(1.0, finite_or(cfg.min_boomerang_dist_in, def.min_boomerang_dist_in));
    cfg.max_boomerang_dist_in = std::max(cfg.min_boomerang_dist_in, finite_or(cfg.max_boomerang_dist_in, def.max_boomerang_dist_in));
    cfg.default_boomerang_dist_in = std::clamp(finite_or(cfg.default_boomerang_dist_in, def.default_boomerang_dist_in), cfg.min_boomerang_dist_in, cfg.max_boomerang_dist_in);

    cfg.min_dlead = std::clamp(finite_or(cfg.min_dlead, def.min_dlead), 0.0, 1.0);
    cfg.max_dlead = std::clamp(finite_or(cfg.max_dlead, def.max_dlead), cfg.min_dlead, 1.0);
    cfg.default_dlead = std::clamp(finite_or(cfg.default_dlead, def.default_dlead), cfg.min_dlead, cfg.max_dlead);

    cfg.min_turn_bias = std::clamp(finite_or(cfg.min_turn_bias, def.min_turn_bias), 0.0, 1.0);
    cfg.max_turn_bias = std::clamp(finite_or(cfg.max_turn_bias, def.max_turn_bias), cfg.min_turn_bias, 1.0);
    cfg.default_turn_bias = std::clamp(finite_or(cfg.default_turn_bias, def.default_turn_bias), cfg.min_turn_bias, cfg.max_turn_bias);

    return cfg;
}

double wrap180(double angle)
{
    angle = std::fmod(angle + 180.0, 360.0);
    if (angle < 0.0) angle += 360.0;
    return angle - 180.0;
}

double slew_step(double current, double target, double max_up, double max_down)
{
    double diff = target - current;
    if (diff > max_up) return current + max_up;
    if (diff < -max_down) return current - max_down;
    return target;
}

}

AdaptivePP adaptivePP(&chassis);

AdaptivePP::AdaptivePP(ez::Drive* chassis_ref, const AdaptivePPConfig& cfg)
    : chassis(chassis_ref),
      config(sanitize_config(cfg)),
      current_lookahead(config.default_lookahead_in),
      saved_lookahead(config.default_lookahead_in),
      saved_boomerang_dist(config.default_boomerang_dist_in),
      saved_dlead(config.default_dlead),
      saved_turn_bias(config.default_turn_bias),
      last_written_lookahead(config.default_lookahead_in),
      last_written_boomerang_dist(config.default_boomerang_dist_in),
      last_written_dlead(config.default_dlead),
      last_written_turn_bias(config.default_turn_bias),
      cur_boomerang_dist(config.default_boomerang_dist_in),
      cur_dlead(config.default_dlead),
      cur_turn_bias(config.default_turn_bias)
{
}

void AdaptivePP::start_task()
{
    reset();
    if (supervisor_task == nullptr)
    {
        is_running.store(true);
        supervisor_task = new pros::Task(task_trampoline, this, "Adaptive PP Task");
    }
}

void AdaptivePP::stop_task()
{
    is_running.store(false);
    if (supervisor_task != nullptr)
    {
        {
            MutexGuard lock(state_mutex);
            supervisor_task->remove();
        }
        delete supervisor_task;
        supervisor_task = nullptr;
    }
    MutexGuard lock(state_mutex);
    AdaptivePPConfig cfg = config;
    restore_defaults(cfg);
    was_active = false;
    idle_ticks = 0;
}

void AdaptivePP::set_enabled(bool en)
{
    bool prev = enabled.exchange(en);
    if (prev && !en)
    {
        MutexGuard lock(state_mutex);
        AdaptivePPConfig cfg = config;
        restore_defaults(cfg);
        was_active = false;
        idle_ticks = 0;
    }
    else if (!prev && en)
    {
        MutexGuard lock(state_mutex);
        has_prev = false;
        idle_ticks = 0;
        filtered_speed.store(0.0);
        filtered_omega.store(0.0);
    }
}

bool AdaptivePP::is_enabled() const
{
    return enabled.load();
}

void AdaptivePP::set_config(const AdaptivePPConfig& cfg)
{
    MutexGuard lock(state_mutex);
    config = sanitize_config(cfg);
}

AdaptivePPConfig AdaptivePP::get_config() const
{
    MutexGuard lock(state_mutex);
    return config;
}

double AdaptivePP::get_current_lookahead() const
{
    return current_lookahead.load();
}

double AdaptivePP::get_filtered_speed() const
{
    return filtered_speed.load();
}

double AdaptivePP::get_filtered_omega() const
{
    return filtered_omega.load();
}

void AdaptivePP::reset()
{
    MutexGuard lock(state_mutex);
    has_prev = false;
    was_active = false;
    idle_ticks = 0;
    filtered_speed.store(0.0);
    filtered_omega.store(0.0);
    if (chassis != nullptr)
    {
        capture_saved_from_chassis();
    }
    else
    {
        double target_l = has_saved_settings ? saved_lookahead : config.default_lookahead_in;
        current_lookahead.store(target_l);
        last_written_lookahead = target_l;
    }
}

void AdaptivePP::on_motion_end()
{
    MutexGuard lock(state_mutex);
    AdaptivePPConfig cfg = config;
    restore_defaults(cfg);
    was_active = false;
    idle_ticks = 0;
}

void AdaptivePP::capture_saved_from_chassis()
{
    if (chassis == nullptr) return;
    double l = chassis->odom_look_ahead_get();
    saved_lookahead = (std::isfinite(l) && l > 0.5) ? l : config.default_lookahead_in;
    saved_boomerang_dist = chassis->odom_boomerang_distance_get();
    saved_dlead = chassis->odom_boomerang_dlead_get();
    saved_turn_bias = chassis->odom_turn_bias_get();
    has_saved_settings = true;

    last_written_lookahead = saved_lookahead;
    last_written_boomerang_dist = saved_boomerang_dist;
    last_written_dlead = saved_dlead;
    last_written_turn_bias = saved_turn_bias;

    current_lookahead.store(saved_lookahead);
    cur_boomerang_dist = saved_boomerang_dist;
    cur_dlead = saved_dlead;
    cur_turn_bias = saved_turn_bias;
}

void AdaptivePP::restore_defaults(const AdaptivePPConfig& cfg)
{
    if (chassis == nullptr) return;
    double target_l = has_saved_settings ? saved_lookahead : cfg.default_lookahead_in;
    double target_bd = has_saved_settings ? saved_boomerang_dist : cfg.default_boomerang_dist_in;
    double target_dl = has_saved_settings ? saved_dlead : cfg.default_dlead;
    double target_tb = has_saved_settings ? saved_turn_bias : cfg.default_turn_bias;

    chassis->odom_look_ahead_set(target_l);
    last_written_lookahead = target_l;
    current_lookahead.store(target_l);
    if (cfg.adapt_boomerang)
    {
        chassis->odom_boomerang_distance_set(target_bd);
        chassis->odom_boomerang_dlead_set(target_dl);
        last_written_boomerang_dist = target_bd;
        last_written_dlead = target_dl;
        cur_boomerang_dist = target_bd;
        cur_dlead = target_dl;
    }
    if (cfg.adapt_turn_bias)
    {
        chassis->odom_turn_bias_set(target_tb);
        last_written_turn_bias = target_tb;
        cur_turn_bias = target_tb;
    }
}

void AdaptivePP::task_trampoline(void* context)
{
    auto* self = static_cast<AdaptivePP*>(context);
    while (self->is_running.load())
    {
        self->update_cycle();
        pros::delay(ez::util::DELAY_TIME);
    }
}

void AdaptivePP::update_cycle()
{
    if (chassis == nullptr) return;

    MutexGuard lock(state_mutex);
    AdaptivePPConfig cfg = config;

    ez::pose cur = chassis->odom_pose_get();
    uint32_t now = pros::millis();
    double dt = 0.010;

    if (!std::isfinite(cur.x) || !std::isfinite(cur.y) || !std::isfinite(cur.theta))
    {
        has_prev = false;
        filtered_speed.store(0.0);
        filtered_omega.store(0.0);
        return;
    }

    if (!has_prev)
    {
        prev_x = cur.x;
        prev_y = cur.y;
        prev_theta = cur.theta;
        prev_time_ms = now;
        has_prev = true;
    }
    else
    {
        dt = static_cast<double>(now - prev_time_ms) / 1000.0;
        dt = std::clamp(dt, 0.005, 0.050);

        double dx = cur.x - prev_x;
        double dy = cur.y - prev_y;
        double dtheta = wrap180(cur.theta - prev_theta);
        double step_dist = std::hypot(dx, dy);

        // Pose teleports (e.g. odom_xyt_set / EKF reset) must clear stale velocity state immediately.
        if (step_dist > std::max(1.5, 120.0 * dt) || std::fabs(dtheta) > std::max(15.0, 900.0 * dt))
        {
            filtered_speed.store(0.0);
            filtered_omega.store(0.0);
        }
        else
        {
            double mid_theta_rad = (prev_theta + 0.5 * dtheta) * (3.14159265358979323846 / 180.0);
            double fwd_step = std::fabs(dx * std::sin(mid_theta_rad) + dy * std::cos(mid_theta_rad));
            double raw_v = fwd_step / dt;
            double raw_w = std::fabs(dtheta) / dt;

            double next_v = 0.30 * raw_v + 0.70 * filtered_speed.load();
            double next_w = 0.30 * raw_w + 0.70 * filtered_omega.load();
            filtered_speed.store(next_v);
            filtered_omega.store(next_w);
        }

        prev_x = cur.x;
        prev_y = cur.y;
        prev_theta = cur.theta;
        prev_time_ms = now;
    }

    ez::e_mode mode = chassis->drive_mode_get();
    bool pp_active = (mode == ez::PURE_PURSUIT);
    bool ptp_active = (mode == ez::POINT_TO_POINT) && (cfg.adapt_boomerang || cfg.adapt_turn_bias);
    bool active = enabled.load()
               && !pros::competition::is_disabled()
               && chassis->odom_enabled()
               && !chassis->interfered
               && (pp_active || ptp_active);

    if (!active)
    {
        if (was_active)
        {
            restore_defaults(cfg);
            was_active = false;
            idle_ticks = 0;
        }
        else
        {
            capture_saved_from_chassis();
        }
        return;
    }

    if (!was_active)
    {
        capture_saved_from_chassis();
        double init_l = std::clamp(saved_lookahead, cfg.min_lookahead_in, cfg.max_lookahead_in);
        current_lookahead.store(init_l);
        cur_boomerang_dist = std::clamp(saved_boomerang_dist, cfg.min_boomerang_dist_in, cfg.max_boomerang_dist_in);
        cur_dlead = std::clamp(saved_dlead, cfg.min_dlead, cfg.max_dlead);
        cur_turn_bias = std::clamp(saved_turn_bias, cfg.min_turn_bias, cfg.max_turn_bias);
        idle_ticks = 0;
        was_active = true;
    }
    else
    {
        double live_l = chassis->odom_look_ahead_get();
        if (std::isfinite(live_l) && live_l > 0.5 && std::fabs(live_l - last_written_lookahead) > 1e-3)
        {
            saved_lookahead = live_l;
            has_saved_settings = true;
            last_written_lookahead = live_l;
            current_lookahead.store(std::clamp(live_l, cfg.min_lookahead_in, cfg.max_lookahead_in));
        }

        if (cfg.adapt_boomerang)
        {
            double live_bd = chassis->odom_boomerang_distance_get();
            if (std::isfinite(live_bd) && std::fabs(live_bd - last_written_boomerang_dist) > 1e-3)
            {
                saved_boomerang_dist = live_bd;
                has_saved_settings = true;
                last_written_boomerang_dist = live_bd;
                cur_boomerang_dist = std::clamp(live_bd, cfg.min_boomerang_dist_in, cfg.max_boomerang_dist_in);
            }
            double live_dl = chassis->odom_boomerang_dlead_get();
            if (std::isfinite(live_dl) && std::fabs(live_dl - last_written_dlead) > 1e-3)
            {
                saved_dlead = live_dl;
                has_saved_settings = true;
                last_written_dlead = live_dl;
                cur_dlead = std::clamp(live_dl, cfg.min_dlead, cfg.max_dlead);
            }
        }

        if (cfg.adapt_turn_bias)
        {
            double live_tb = chassis->odom_turn_bias_get();
            if (std::isfinite(live_tb) && std::fabs(live_tb - last_written_turn_bias) > 1e-3)
            {
                saved_turn_bias = live_tb;
                has_saved_settings = true;
                last_written_turn_bias = live_tb;
                cur_turn_bias = std::clamp(live_tb, cfg.min_turn_bias, cfg.max_turn_bias);
            }
        }
    }

    double raw_xy_err = chassis->xyPID.error;
    bool xy_err_valid = std::isfinite(raw_xy_err);
    double dist_rem = xy_err_valid ? std::fabs(raw_xy_err) : 0.0;

    if (!xy_err_valid || dist_rem < 5.0)
    {
        return;
    }

    double v = filtered_speed.load();
    double w = filtered_omega.load();
    double dt_scale = std::clamp(dt / 0.010, 0.5, 2.5);

    double path_spacing = chassis->odom_path_spacing_get();
    double min_l = std::clamp(
        std::max(cfg.min_lookahead_in, (std::isfinite(path_spacing) && path_spacing > 0.0) ? (path_spacing * 3.0) : 0.0),
        cfg.min_lookahead_in,
        cfg.max_lookahead_in);

    if (v < 1.0 && w < 10.0)
    {
        idle_ticks++;
        if (idle_ticks >= 20)
        {
            if (pp_active)
            {
                double idle_target = std::clamp(saved_lookahead, min_l, cfg.max_lookahead_in);
                double l_next = slew_step(current_lookahead.load(),
                                          idle_target,
                                          cfg.max_expand_per_tick * dt_scale,
                                          cfg.max_contract_per_tick * dt_scale);
                if (std::isfinite(l_next))
                {
                    current_lookahead.store(l_next);
                    if (std::fabs(l_next - last_written_lookahead) >= cfg.write_deadband_in)
                    {
                        chassis->odom_look_ahead_set(l_next);
                        last_written_lookahead = l_next;
                    }
                }
            }
            return;
        }
    }
    else
    {
        idle_ticks = 0;
    }

    double raw_a_err = chassis->current_a_odomPID.error;
    double raw_ang_err = chassis->odom_angularPID.error;
    double alpha_deg = std::isfinite(raw_a_err) ? std::fabs(raw_a_err) : 0.0;
    if (alpha_deg < 1e-4 && std::isfinite(raw_ang_err))
    {
        alpha_deg = std::fabs(raw_ang_err);
    }
    alpha_deg = std::clamp(alpha_deg, 0.0, 45.0);

    if (pp_active)
    {
        double speed_floor = std::clamp(min_l + cfg.speed_floor_gain * v,
                                        min_l,
                                        cfg.max_lookahead_in);

        double l_raw = cfg.base_lookahead_in
                     + cfg.velocity_gain * v
                     - cfg.omega_damping_gain * w
                     - cfg.heading_err_damping_gain * alpha_deg;

        double l_target = std::clamp(l_raw, speed_floor, cfg.max_lookahead_in);
        double l_next = slew_step(current_lookahead.load(),
                                  l_target,
                                  cfg.max_expand_per_tick * dt_scale,
                                  cfg.max_contract_per_tick * dt_scale);
        if (std::isfinite(l_next))
        {
            current_lookahead.store(l_next);
            if (std::fabs(l_next - last_written_lookahead) >= cfg.write_deadband_in)
            {
                chassis->odom_look_ahead_set(l_next);
                last_written_lookahead = l_next;
            }
        }
    }

    if (cfg.adapt_boomerang)
    {
        double straightness = std::clamp(1.0 - (alpha_deg / 60.0) - (w / 240.0) * 0.5, 0.0, 1.0);
        double speed_norm = std::clamp(v / 70.0, 0.0, 1.0);

        double b_target = cfg.min_boomerang_dist_in
                        + (cfg.max_boomerang_dist_in - cfg.min_boomerang_dist_in)
                        * (0.65 * speed_norm + 0.35 * straightness);
        b_target = std::clamp(b_target, cfg.min_boomerang_dist_in, cfg.max_boomerang_dist_in);
        cur_boomerang_dist = slew_step(cur_boomerang_dist,
                                       b_target,
                                       cfg.max_expand_per_tick * 1.2 * dt_scale,
                                       cfg.max_contract_per_tick * 1.2 * dt_scale);
        chassis->odom_boomerang_distance_set(cur_boomerang_dist);
        last_written_boomerang_dist = cur_boomerang_dist;

        double dlead_target = cfg.min_dlead + (cfg.max_dlead - cfg.min_dlead) * straightness;
        dlead_target = std::clamp(dlead_target, cfg.min_dlead, cfg.max_dlead);
        cur_dlead = slew_step(cur_dlead, dlead_target, 0.02 * dt_scale, 0.02 * dt_scale);
        chassis->odom_boomerang_dlead_set(cur_dlead);
        last_written_dlead = cur_dlead;
    }

    if (cfg.adapt_turn_bias)
    {
        double corner_severity = std::clamp(std::max(alpha_deg / 55.0, w / 220.0), 0.0, 1.0);
        double active_bias = cfg.max_turn_bias - (cfg.max_turn_bias - cfg.min_turn_bias) * corner_severity;
        double fade_dist = std::clamp(dist_rem / 6.0, 0.0, 1.0);
        double fade_vel = std::clamp(v / 12.0, 0.0, 1.0);
        double fade = std::min(fade_dist, fade_vel);
        double bias_target = saved_turn_bias + (active_bias - saved_turn_bias) * fade;
        bias_target = std::clamp(bias_target, std::min(cfg.min_turn_bias, saved_turn_bias), std::max(cfg.max_turn_bias, saved_turn_bias));
        cur_turn_bias = slew_step(cur_turn_bias, bias_target, 0.025 * dt_scale, 0.025 * dt_scale);
        chassis->odom_turn_bias_set(cur_turn_bias);
        last_written_turn_bias = cur_turn_bias;
    }
}
