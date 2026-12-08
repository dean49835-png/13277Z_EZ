#include "kalmanfilter.hpp"
#include "driftprofile.hpp"
#include <cmath>
#include <algorithm>
#include <climits>

using namespace std;
using namespace pros;

namespace KalmanFilter {

namespace {

constexpr float DEG_TO_RAD = static_cast<float>(M_PI) / 180.0f;

float wrap180(float angle)
{
    angle -= 360.0f * static_cast<int>(angle / 360.0f);
    if (angle > 180.0f) angle -= 360.0f;
    else if (angle <= -180.0f) angle += 360.0f;
    return angle;
}

float wrap_rad(float rad)
{
    constexpr float TWO_PI = 2.0f * static_cast<float>(M_PI);
    rad -= TWO_PI * static_cast<int>(rad / TWO_PI);
    if (rad > static_cast<float>(M_PI)) rad -= TWO_PI;
    else if (rad <= -static_cast<float>(M_PI)) rad += TWO_PI;
    return rad;
}

bool segment_hits_center_box(float x0, float y0, float x1, float y1, float half_size)
{
    float dx = x1 - x0;
    float dy = y1 - y0;
    float t_min = 0.0f;
    float t_max = 1.0f;

    auto clip = [&](float p, float q) -> bool
    {
        if (std::fabs(p) < 1e-6f)
        {
            return q >= 0.0f;
        }
        float r = q / p;
        if (p < 0.0f)
        {
            if (r > t_max) return false;
            if (r > t_min) t_min = r;
        }
        else
        {
            if (r < t_min) return false;
            if (r < t_max) t_max = r;
        }
        return true;
    };

    if (!clip(-dx, x0 + half_size)) return false;
    if (!clip(dx, half_size - x0)) return false;
    if (!clip(-dy, y0 + half_size)) return false;
    if (!clip(dy, half_size - y0)) return false;
    return t_min <= t_max;
}

struct RayEval {
    bool valid = false;
    int axis = -1;
    int wall_sign = 0;
    float z = 0.0f;
    float reach = 0.0f;
    float h = 0.0f;
    float innovation = 0.0f;
    float R = 1.0f;
    float H[3] = {0.0f, 0.0f, 0.0f};
    float cand_pos = 0.0f;
    float abs_dir = 0.0f;
    float hit_ortho = 0.0f;
    bool margin_ok = false;
    bool wide_margin_ok = false;
    bool center_hit = false;
    bool obstacle_latched = false;
    int stable_streak = 0;
    int static_streak = 0;
    int32_t confidence = 0;
    int pair = 0;
};

struct SensorGeometry {
    const Sensors* spec = nullptr;
    float bx_body = 0.0f;
    float by_body = 0.0f;
    float ox_body = 0.0f;
    float oy_body = 0.0f;
    int pair = 0;
};

}

Localization::Localization(DriftChassis* chassis_ref, const CardinalDistanceConfig& conf)
    : chassis(chassis_ref), config(conf)
{
    init_covariance(25.0f, (0.75f * DEG_TO_RAD) * (0.75f * DEG_TO_RAD));
    if (chassis_ref == &(::chassis))
    {
        ::chassis.attach_localizer(this);
    }
}

void Localization::init_covariance(float pos_var, float theta_var)
{
    for (int r = 0; r < 3; ++r)
    {
        for (int c = 0; c < 3; ++c)
        {
            P[r][c] = 0.0f;
        }
    }
    P[0][0] = pos_var;
    P[1][1] = pos_var;
    P[2][2] = theta_var;
}

void Localization::predict(float dx_odom, float dy_odom, float dtheta_rad, float dt)
{
    ekf_x += dx_odom;
    ekf_y += dy_odom;
    ekf_theta = wrap_rad(ekf_theta + dtheta_rad);

    float F[3][3] = {
        {1.0f, 0.0f, dy_odom},
        {0.0f, 1.0f, -dx_odom},
        {0.0f, 0.0f, 1.0f}
    };

    float dist_moved = std::hypot(dx_odom, dy_odom);
    float abs_dtheta = std::fabs(dtheta_rad);
    float q_xy = 0.0020f * dist_moved + 0.0040f * dist_moved * dist_moved + 0.015f * abs_dtheta + 0.00001f;
    float q_theta = 0.00002f * abs_dtheta + 0.000002f * dt;

    float FP[3][3] = {};
    for (int r = 0; r < 3; ++r)
    {
        for (int c = 0; c < 3; ++c)
        {
            FP[r][c] = F[r][0] * P[0][c] + F[r][1] * P[1][c] + F[r][2] * P[2][c];
        }
    }

    float P_next[3][3] = {};
    for (int r = 0; r < 3; ++r)
    {
        for (int c = 0; c < 3; ++c)
        {
            P_next[r][c] = FP[r][0] * F[c][0] + FP[r][1] * F[c][1] + FP[r][2] * F[c][2];
        }
    }

    P_next[0][0] += q_xy;
    P_next[1][1] += q_xy;
    P_next[2][2] += q_theta;

    for (int r = 0; r < 3; ++r)
    {
        for (int c = 0; c < 3; ++c)
        {
            P[r][c] = 0.5f * (P_next[r][c] + P_next[c][r]);
        }
        if (P[r][r] < 1e-6f) P[r][r] = 1e-6f;
    }
}

void Localization::apply_scalar_update(const float H[3], float innovation, float R, const float max_step[3], bool clamp_steps)
{
    float PHt[3] = {
        P[0][0] * H[0] + P[0][1] * H[1] + P[0][2] * H[2],
        P[1][0] * H[0] + P[1][1] * H[1] + P[1][2] * H[2],
        P[2][0] * H[0] + P[2][1] * H[1] + P[2][2] * H[2]
    };

    float S = H[0] * PHt[0] + H[1] * PHt[1] + H[2] * PHt[2] + R;
    if (S <= 1e-6f) return;

    float invS = 1.0f / S;
    float K[3] = { PHt[0] * invS, PHt[1] * invS, PHt[2] * invS };

    if (clamp_steps)
    {
        float gain_scale = 1.0f;
        float pos_gain = (std::fabs(H[0]) >= std::fabs(H[1])) ? (K[0] * H[0]) : (K[1] * H[1]);
        float max_blend = std::clamp(config.correction_blend * 1.5f, 0.12f, 0.55f);
        if (pos_gain > max_blend && pos_gain > 1e-6f)
        {
            gain_scale = std::min(gain_scale, max_blend / pos_gain);
        }
        for (int r = 0; r < 3; ++r)
        {
            float step_r = std::fabs(K[r] * gain_scale * innovation);
            if (step_r > max_step[r] && step_r > 1e-6f)
            {
                gain_scale *= (max_step[r] / step_r);
            }
        }
        K[0] *= gain_scale;
        K[1] *= gain_scale;
        K[2] *= gain_scale;
    }

    ekf_x += K[0] * innovation;
    ekf_y += K[1] * innovation;
    ekf_theta = wrap_rad(ekf_theta + K[2] * innovation);

    float IKH[3][3];
    for (int r = 0; r < 3; ++r)
    {
        for (int c = 0; c < 3; ++c)
        {
            IKH[r][c] = ((r == c) ? 1.0f : 0.0f) - K[r] * H[c];
        }
    }

    float tmp[3][3] = {};
    for (int r = 0; r < 3; ++r)
    {
        for (int c = 0; c < 3; ++c)
        {
            tmp[r][c] = IKH[r][0] * P[0][c] + IKH[r][1] * P[1][c] + IKH[r][2] * P[2][c];
        }
    }

    float P_new[3][3] = {};
    for (int r = 0; r < 3; ++r)
    {
        for (int c = 0; c < 3; ++c)
        {
            P_new[r][c] = tmp[r][0] * IKH[c][0] + tmp[r][1] * IKH[c][1] + tmp[r][2] * IKH[c][2] + K[r] * R * K[c];
        }
    }

    for (int r = 0; r < 3; ++r)
    {
        for (int c = 0; c < 3; ++c)
        {
            P[r][c] = 0.5f * (P_new[r][c] + P_new[c][r]);
        }
        if (P[r][r] < 1e-6f) P[r][r] = 1e-6f;
    }
}

void Localization::set_alignment(Alignment mode)
{
    alignment_mode.store(mode);
    if (mode == FIELD_CENTERED)
    {
        request_initial_lock();
    }
}

Alignment Localization::get_alignment() const
{
    return alignment_mode.load();
}

void Localization::request_initial_lock()
{
    initial_x_locked.store(false);
    initial_y_locked.store(false);
    init_covariance(25.0f, (0.75f * DEG_TO_RAD) * (0.75f * DEG_TO_RAD));
    filt_vx = 0.0f;
    filt_vy = 0.0f;
    filt_omega = 0.0f;
    kidnap_ticks_x = 0;
    kidnap_ticks_y = 0;
    uncommanded_motion_ticks = 0;
    last_kidnap_ms[0] = 0;
    last_kidnap_ms[1] = 0;
    filter_front.reset();
    filter_back.reset();
    filter_left.reset();
    filter_right.reset();
}

void Localization::start_task()
{
    if (localization == nullptr)
    {
        has_prev = false;
        filt_vx = 0.0f;
        filt_vy = 0.0f;
        filt_omega = 0.0f;
        is_running.store(true);
        localization = new Task(task_trampoline, this, "Distance Localizer Task");
    }
}

void Localization::stop_task()
{
    is_running.store(false);
    if (localization != nullptr)
    {
        cycle_mutex.take(TIMEOUT_MAX);
        localization->remove();
        cycle_mutex.give();
        delete localization;
        localization = nullptr;
    }
}

void Localization::task_trampoline(void* context)
{
    auto* self = static_cast<Localization*>(context);
    while (self->is_running.load())
    {
        self->update_cycle();
        delay(20);
    }
}

void Localization::update()
{
    if (alignment_mode.load() != FIELD_CENTERED) return;

    for (int i = 0; i < 4; ++i)
    {
        if (i < 2)
        {
            initial_x_locked.store(false);
            initial_y_locked.store(false);
        }
        update_cycle();
        if (i >= 2 && initial_x_locked.load() && initial_y_locked.load()) break;
        if (i < 3) delay(20);
    }
}

void Localization::update_cycle()
{
    if (chassis == nullptr) return;
    if (alignment_mode.load() != FIELD_CENTERED) return;

    cycle_mutex.take(TIMEOUT_MAX);

    ez::pose snapshot = chassis->getPose();
    float snap_x = static_cast<float>(snapshot.x);
    float snap_y = static_cast<float>(snapshot.y);
    float snap_theta = static_cast<float>(snapshot.theta);
    uint32_t now = millis();

    bool need_initial_x = !initial_x_locked.load();
    bool need_initial_y = !initial_y_locked.load();

    float dt = (prev_time > 0) ? (static_cast<float>(now - prev_time) / 1000.0f) : 0.02f;
    dt = std::clamp(dt, 0.005f, 0.10f);

    float dx_odom = 0.0f;
    float dy_odom = 0.0f;
    float dtheta_deg = 0.0f;
    float dist_moved = 0.0f;
    float turn_rate = 0.0f;
    bool is_chassis_busy = chassis->isInMotion();
    bool is_stationary = false;

    if (!has_prev)
    {
        ekf_x = snap_x;
        ekf_y = snap_y;
        ekf_theta = wrap_rad(snap_theta * DEG_TO_RAD);
        prev_x = snap_x;
        prev_y = snap_y;
        prev_heading = snap_theta;
        prev_time = now;
        has_prev = true;
        is_stationary = !is_chassis_busy;
    }
    else
    {
        dx_odom = snap_x - prev_x;
        dy_odom = snap_y - prev_y;
        dtheta_deg = wrap180(snap_theta - prev_heading);
        dist_moved = std::hypot(dx_odom, dy_odom);
        turn_rate = std::fabs(dtheta_deg) / dt;

        bool manual_reset_detected = (std::fabs(dx_odom) > 8.0f || std::fabs(dy_odom) > 8.0f || std::fabs(dtheta_deg) > 45.0f) && dt <= 0.05f;
        if (manual_reset_detected)
        {
            ekf_x = snap_x;
            ekf_y = snap_y;
            ekf_theta = wrap_rad(snap_theta * DEG_TO_RAD);
            init_covariance(4.0f, (0.75f * DEG_TO_RAD) * (0.75f * DEG_TO_RAD));
            filt_vx = 0.0f;
            filt_vy = 0.0f;
            filt_omega = 0.0f;
            filter_front.reset_tracking();
            filter_back.reset_tracking();
            filter_left.reset_tracking();
            filter_right.reset_tracking();
        }
        else
        {
            float dtheta_rad = dtheta_deg * DEG_TO_RAD;
            predict(dx_odom, dy_odom, dtheta_rad, dt);

            float raw_vx = dx_odom / dt;
            float raw_vy = dy_odom / dt;
            float raw_omega = dtheta_rad / dt;
            filt_vx = 0.45f * raw_vx + 0.55f * filt_vx;
            filt_vy = 0.45f * raw_vy + 0.55f * filt_vy;
            filt_omega = 0.45f * raw_omega + 0.55f * filt_omega;

            is_stationary = !is_chassis_busy && dist_moved < 0.08f && std::fabs(dtheta_deg) < 0.35f;

            if (pros::competition::is_autonomous() && !is_chassis_busy && turn_rate > 6.0f && dist_moved < 0.05f)
            {
                if (uncommanded_motion_ticks < 25) uncommanded_motion_ticks++;
            }
            else if (is_stationary && uncommanded_motion_ticks > 0)
            {
                if ((now & 1u) == 0u) uncommanded_motion_ticks--;
            }
        }

        prev_x = snap_x;
        prev_y = snap_y;
        prev_heading = snap_theta;
        prev_time = now;
    }

    SensorFilter* filters[4] = { &filter_front, &filter_back, &filter_right, &filter_left };

    if (!need_initial_x && !need_initial_y && turn_rate > config.max_turn_rate_dps)
    {
        for (int i = 0; i < 4; ++i)
        {
            filters[i]->last_dist = -1.0f;
            filters[i]->last_expected = -1.0f;
            filters[i]->stable_streak = 0;
        }
        float H_imu[3] = {0.0f, 0.0f, 1.0f};
        float imu_inn = wrap_rad(snap_theta * DEG_TO_RAD - ekf_theta);
        float max_imu_step[3] = {0.0f, 0.0f, 1.0f};
        apply_scalar_update(H_imu, imu_inn, (0.65f * DEG_TO_RAD) * (0.65f * DEG_TO_RAD), max_imu_step, false);
        cycle_mutex.give();
        return;
    }

    float min_x = (config.field_min_x != 0.0f) ? config.field_min_x : (-config.field_width * 0.5f);
    float max_x = min_x + config.field_width;
    float min_y = (config.field_min_y != 0.0f) ? config.field_min_y : (-config.field_length * 0.5f);
    float max_y = min_y + config.field_length;
    float margin = std::clamp(config.wall_margin, 1.0f, 6.0f);

    float active_max_deg = std::clamp(config.max_angle_deg, 10.0f, 55.0f);
    float min_cos = std::cos(active_max_deg * DEG_TO_RAD);

    SensorGeometry geoms[4] = {
        {&config.front,  0.0f,  1.0f, 1.0f, 0.0f, 0},
        {&config.back,   0.0f, -1.0f, 1.0f, 0.0f, 0},
        {&config.right,  1.0f,  0.0f, 0.0f, 1.0f, 1},
        {&config.left,  -1.0f,  0.0f, 0.0f, 1.0f, 1}
    };

    float dists[4] = {-1.0f, -1.0f, -1.0f, -1.0f};
    float conf_scales[4] = {1.0f, 1.0f, 1.0f, 1.0f};
    int32_t confs[4] = {0, 0, 0, 0};
    bool out_of_range_far[4] = {false, false, false, false};

    for (int i = 0; i < 4; ++i)
    {
        const Sensors* spec = geoms[i].spec;
        if (spec == nullptr || spec->device == nullptr) continue;

        int32_t raw_mm = spec->device->get_distance();
        if (raw_mm == INT_MAX || raw_mm == PROS_ERR)
        {
            dists[i] = filters[i]->update(-1.0f);
            continue;
        }
        if (raw_mm > 2000 && raw_mm <= 10000)
        {
            out_of_range_far[i] = true;
            dists[i] = filters[i]->update(-1.0f);
            continue;
        }
        if (raw_mm < 20 || raw_mm > 2000)
        {
            dists[i] = filters[i]->update(-1.0f);
            continue;
        }
        int32_t confidence = spec->device->get_confidence();
        if (raw_mm > 300 && confidence < std::min(config.min_confidence, 12))
        {
            dists[i] = filters[i]->update(-1.0f);
            continue;
        }
        confs[i] = confidence;
        conf_scales[i] = (confidence > 0) ? std::clamp(32.0f / static_cast<float>(confidence), 0.8f, 3.0f) : 2.0f;
        dists[i] = filters[i]->update(static_cast<float>(raw_mm) / 25.4f);
    }

    float lag_sec = (std::hypot(filt_vx, filt_vy) >= 0.5f || std::fabs(filt_omega) >= 0.05f) ? 0.025f : 0.0f;
    float base_theta_rad = (need_initial_x || need_initial_y) ? wrap_rad(snap_theta * DEG_TO_RAD) : ekf_theta;

    auto compute_ray_geometry = [&](int i, float cx, float cy, float ctheta, bool force_cardinal, RayEval& out)
    {
        out = RayEval{};
        float dist = dists[i];
        if (dist < 0.0f || geoms[i].spec == nullptr || geoms[i].spec->device == nullptr) return;

        float eval_x = cx - lag_sec * filt_vx;
        float eval_y = cy - lag_sec * filt_vy;
        float eval_t = wrap_rad(ctheta - lag_sec * filt_omega);

        float cos_t = std::cos(eval_t);
        float sin_t = std::sin(eval_t);

        float bx = geoms[i].bx_body * cos_t + geoms[i].by_body * sin_t;
        float by = -geoms[i].bx_body * sin_t + geoms[i].by_body * cos_t;
        float ox = geoms[i].ox_body * cos_t + geoms[i].oy_body * sin_t;
        float oy = -geoms[i].ox_body * sin_t + geoms[i].oy_body * cos_t;

        float offset = std::fabs(geoms[i].spec->offset);
        float lateral = geoms[i].spec->lateral;
        float reach = dist + offset;
        if (reach < 1.0f) return;

        float dxs = offset * bx + lateral * ox;
        float dys = offset * by + lateral * oy;
        float xs = eval_x + dxs;
        float ys = eval_y + dys;

        int axis = -1;
        int wall_sign = 0;
        float wall_coord = 0.0f;
        float h = -1.0f;
        float abs_dir = 0.0f;
        float hit_ortho = 0.0f;

        bool out_of_bounds = (xs <= min_x || xs >= max_x || ys <= min_y || ys >= max_y);
        if (force_cardinal || out_of_bounds)
        {
            if (std::fabs(by) >= min_cos && std::fabs(by) >= std::fabs(bx))
            {
                axis = 1;
                wall_sign = (by > 0.0f) ? 1 : -1;
                wall_coord = (wall_sign > 0) ? max_y : min_y;
                h = (wall_coord - ys) / by;
                abs_dir = std::fabs(by);
                hit_ortho = xs + std::max(h, 0.0f) * bx;
            }
            else if (std::fabs(bx) >= min_cos && std::fabs(bx) >= std::fabs(by))
            {
                axis = 0;
                wall_sign = (bx > 0.0f) ? 1 : -1;
                wall_coord = (wall_sign > 0) ? max_x : min_x;
                h = (wall_coord - xs) / bx;
                abs_dir = std::fabs(bx);
                hit_ortho = ys + std::max(h, 0.0f) * by;
            }
        }
        else
        {
            float tx = 1e9f;
            int ws_x = 0;
            float wc_x = 0.0f;
            if (std::fabs(bx) > 1e-4f)
            {
                ws_x = (bx > 0.0f) ? 1 : -1;
                wc_x = (ws_x > 0) ? max_x : min_x;
                float t = (wc_x - xs) / bx;
                if (t > 0.0f) tx = t;
            }

            float ty = 1e9f;
            int ws_y = 0;
            float wc_y = 0.0f;
            if (std::fabs(by) > 1e-4f)
            {
                ws_y = (by > 0.0f) ? 1 : -1;
                wc_y = (ws_y > 0) ? max_y : min_y;
                float t = (wc_y - ys) / by;
                if (t > 0.0f) ty = t;
            }

            if (tx < ty && tx < 1e8f)
            {
                axis = 0;
                wall_sign = ws_x;
                wall_coord = wc_x;
                h = tx;
                abs_dir = std::fabs(bx);
                hit_ortho = ys + h * by;
            }
            else if (ty < 1e8f)
            {
                axis = 1;
                wall_sign = ws_y;
                wall_coord = wc_y;
                h = ty;
                abs_dir = std::fabs(by);
                hit_ortho = xs + h * bx;
            }
        }

        if (axis < 0 || abs_dir < min_cos) return;
        if (!force_cardinal && !out_of_bounds && h <= 0.1f) return;

        out.axis = axis;
        out.wall_sign = wall_sign;
        out.z = dist;
        out.reach = reach;
        out.h = h;
        out.innovation = dist - h;
        out.abs_dir = abs_dir;
        out.hit_ortho = hit_ortho;
        out.pair = geoms[i].pair;
        out.confidence = confs[i];
        out.obstacle_latched = filters[i]->obstacle_latched;
        out.static_streak = filters[i]->static_streak;
        out.stable_streak = filters[i]->stable_streak;

        if (axis == 0)
        {
            out.H[0] = -1.0f / bx;
            out.H[1] = 0.0f;
            out.H[2] = -(dys / bx) - std::max(h, 0.0f) * (by / bx);
            out.cand_pos = wall_coord - (dist * bx + dxs) + (cx - eval_x);
            out.margin_ok = (hit_ortho >= min_y + margin && hit_ortho <= max_y - margin);
            out.wide_margin_ok = (hit_ortho >= min_y + margin * 2.0f && hit_ortho <= max_y - margin * 2.0f);
        }
        else
        {
            out.H[0] = 0.0f;
            out.H[1] = -1.0f / by;
            out.H[2] = (dxs / by) + std::max(h, 0.0f) * (bx / by);
            out.cand_pos = wall_coord - (dist * by + dys) + (cy - eval_y);
            out.margin_ok = (hit_ortho >= min_x + margin && hit_ortho <= max_x - margin);
            out.wide_margin_ok = (hit_ortho >= min_x + margin * 2.0f && hit_ortho <= max_x - margin * 2.0f);
        }

        float meas_hx = xs + dist * bx;
        float meas_hy = ys + dist * by;
        float wall_hx = (axis == 0) ? wall_coord : hit_ortho;
        float wall_hy = (axis == 1) ? wall_coord : hit_ortho;
        if (std::fabs(meas_hx) <= 16.0f && std::fabs(meas_hy) <= 16.0f &&
            segment_hits_center_box(xs, ys, wall_hx, wall_hy, 14.0f))
        {
            out.center_hit = true;
        }

        float turn_inflate = (turn_rate > 25.0f) ? (1.0f + ((turn_rate - 25.0f) / 45.0f) * ((turn_rate - 25.0f) / 45.0f)) : 1.0f;
        out.R = conf_scales[i] * turn_inflate * (0.032f + 0.00012f * reach * reach) / (abs_dir * abs_dir);

        if ((axis == 0 && (out.cand_pos < min_x - 2.0f || out.cand_pos > max_x + 2.0f)) ||
            (axis == 1 && (out.cand_pos < min_y - 2.0f || out.cand_pos > max_y + 2.0f)))
        {
            out.valid = false;
            return;
        }

        out.valid = true;
    };

    RayEval evals[4];
    bool force_card = (need_initial_x || need_initial_y);

    for (int i = 0; i < 4; ++i)
    {
        compute_ray_geometry(i, ekf_x, ekf_y, base_theta_rad, force_card, evals[i]);
        if (!evals[i].valid)
        {
            filters[i]->last_dist = -1.0f;
            filters[i]->last_expected = -1.0f;
            filters[i]->stable_streak = 0;
            continue;
        }

        if (!force_card)
        {
            if (filters[i]->last_dist >= 0.0f && filters[i]->last_expected >= 0.0f)
            {
                float dz = evals[i].z - filters[i]->last_dist;
                float dh = evals[i].h - filters[i]->last_expected;
                float dr = dz - dh;
                if (dr < -3.0f)
                {
                    filters[i]->obstacle_latched = true;
                    filters[i]->stable_streak = 0;
                }
                else if (std::fabs(dr) <= 0.90f + 0.08f * std::fabs(dh))
                {
                    if (filters[i]->stable_streak < 50) filters[i]->stable_streak++;
                }
                else if (dr > 3.0f)
                {
                    filters[i]->stable_streak = 0;
                }
                else
                {
                    if (filters[i]->stable_streak > 0) filters[i]->stable_streak--;
                }
            }
            else
            {
                filters[i]->stable_streak = 1;
            }

            if (filters[i]->obstacle_latched && std::fabs(evals[i].innovation) <= config.single_sensor_max_err && !evals[i].center_hit)
            {
                filters[i]->obstacle_latched = false;
            }

            filters[i]->last_dist = evals[i].z;
            filters[i]->last_expected = evals[i].h;

            evals[i].obstacle_latched = filters[i]->obstacle_latched;
            evals[i].stable_streak = filters[i]->stable_streak;
            evals[i].static_streak = filters[i]->static_streak;
        }
    }

    if (need_initial_x || need_initial_y)
    {
        bool locked_now = false;
        for (int ax = 0; ax < 2; ++ax)
        {
            bool need_ax = (ax == 0) ? need_initial_x : need_initial_y;
            if (!need_ax) continue;

            float sum = 0.0f;
            float r_sum = 0.0f;
            int pair_n = 0;
            bool used[4] = {false, false, false, false};

            for (int i = 0; i < 4; ++i)
            {
                if (!evals[i].valid || evals[i].axis != ax || used[i]) continue;
                for (int j = i + 1; j < 4; ++j)
                {
                    if (!evals[j].valid || evals[j].axis != ax || used[j]) continue;
                    if (evals[i].wall_sign != -evals[j].wall_sign) continue;
                    if (std::fabs(evals[i].cand_pos - evals[j].cand_pos) <= config.tolerance_in)
                    {
                        sum += (evals[i].cand_pos + evals[j].cand_pos) * 0.5f;
                        r_sum += 0.25f * (evals[i].R + evals[j].R);
                        pair_n++;
                        used[i] = true;
                        used[j] = true;
                    }
                }
            }

            float target = 0.0f;
            float meas_r = 1.0f;
            bool found = false;

            if (pair_n > 0)
            {
                target = sum / static_cast<float>(pair_n);
                meas_r = r_sum / static_cast<float>(pair_n);
                found = true;
            }
            else
            {
                int best_idx = -1;
                for (int i = 0; i < 4; ++i)
                {
                    if (!evals[i].valid || evals[i].axis != ax) continue;
                    if (best_idx < 0 || evals[i].reach < evals[best_idx].reach)
                    {
                        best_idx = i;
                    }
                }
                if (best_idx >= 0)
                {
                    target = evals[best_idx].cand_pos;
                    meas_r = evals[best_idx].R;
                    found = true;
                }
            }

            if (found)
            {
                if (ax == 0)
                {
                    ekf_x = target;
                    initial_x_locked.store(true);
                }
                else
                {
                    ekf_y = target;
                    initial_y_locked.store(true);
                }
                P[ax][ax] = std::max(meas_r, 0.01f);
                P[ax][1 - ax] = 0.0f;
                P[1 - ax][ax] = 0.0f;
                P[ax][2] = 0.0f;
                P[2][ax] = 0.0f;
                ekf_theta = wrap_rad(snap_theta * DEG_TO_RAD);
                locked_now = true;
            }
        }

        if (locked_now)
        {
            for (int i = 0; i < 4; ++i)
            {
                filters[i]->reset_tracking();
            }
            ez::pose latest = chassis->getPose();
            float final_x = initial_x_locked.load() ? ekf_x : static_cast<float>(latest.x);
            float final_y = initial_y_locked.load() ? ekf_y : static_cast<float>(latest.y);
            chassis->odom_xy_set(final_x, final_y);
            ekf_x = final_x;
            ekf_y = final_y;
            prev_x = final_x;
            prev_y = final_y;
        }
        cycle_mutex.give();
        return;
    }

    auto opposing_missing_unexpectedly = [&](int idx, const RayEval& bad_eval) -> bool
    {
        int opp_idx = idx ^ 1;
        if (opp_idx < 0 || opp_idx >= 4) return false;
        if (!out_of_range_far[opp_idx]) return false;
        if (geoms[opp_idx].spec == nullptr || geoms[opp_idx].spec->device == nullptr) return false;

        float cos_t = std::cos(ekf_theta);
        float sin_t = std::sin(ekf_theta);
        float opp_bx = geoms[opp_idx].bx_body * cos_t + geoms[opp_idx].by_body * sin_t;
        float opp_by = -geoms[opp_idx].bx_body * sin_t + geoms[opp_idx].by_body * cos_t;
        float opp_ox = geoms[opp_idx].ox_body * cos_t + geoms[opp_idx].oy_body * sin_t;
        float opp_oy = -geoms[opp_idx].ox_body * sin_t + geoms[opp_idx].oy_body * cos_t;

        float offset = std::fabs(geoms[opp_idx].spec->offset);
        float lateral = geoms[opp_idx].spec->lateral;
        float dxs = offset * opp_bx + lateral * opp_ox;
        float dys = offset * opp_by + lateral * opp_oy;

        float opp_dir = (bad_eval.axis == 0) ? opp_bx : opp_by;
        if (bad_eval.wall_sign * opp_dir >= 0.0f) return false;
        if (std::fabs(opp_dir) < min_cos) return false;

        float opp_wall = (opp_dir > 0.0f)
            ? ((bad_eval.axis == 0) ? max_x : max_y)
            : ((bad_eval.axis == 0) ? min_x : min_y);

        float old_pos = (bad_eval.axis == 0) ? (ekf_x + dxs) : (ekf_y + dys);
        float cand_s = (bad_eval.axis == 0) ? (bad_eval.cand_pos + dxs) : (bad_eval.cand_pos + dys);
        float h_opp_old = (opp_wall - old_pos) / opp_dir;
        float h_opp_cand = (opp_wall - cand_s) / opp_dir;

        float ortho_old = (bad_eval.axis == 0) ? (ekf_y + dys) : (ekf_x + dxs);
        float ortho_opp = (bad_eval.axis == 0) ? opp_by : opp_bx;
        float hit_ortho_opp = ortho_old + std::max(h_opp_old, 0.0f) * ortho_opp;
        float o_min = (bad_eval.axis == 0) ? min_y : min_x;
        float o_max = (bad_eval.axis == 0) ? max_y : max_x;
        if (hit_ortho_opp < o_min + margin || hit_ortho_opp > o_max - margin) return false;

        return (h_opp_old > 1.5f && h_opp_old < 66.0f && h_opp_cand > 74.0f);
    };

    auto try_ekf_fusion = [&](int sensor_idx, float maha_limit_sq, float max_innov, bool check_margin, const float max_step[3])
    {
        RayEval seq_eval;
        compute_ray_geometry(sensor_idx, ekf_x, ekf_y, ekf_theta, false, seq_eval);
        if (!seq_eval.valid || seq_eval.center_hit) return;
        if (check_margin && !seq_eval.margin_ok) return;
        if (max_innov > 0.0f && std::fabs(seq_eval.innovation) > max_innov) return;

        float S = seq_eval.H[0] * (P[0][0] * seq_eval.H[0] + P[0][1] * seq_eval.H[1] + P[0][2] * seq_eval.H[2]) +
                  seq_eval.H[1] * (P[1][0] * seq_eval.H[0] + P[1][1] * seq_eval.H[1] + P[1][2] * seq_eval.H[2]) +
                  seq_eval.H[2] * (P[2][0] * seq_eval.H[0] + P[2][1] * seq_eval.H[1] + P[2][2] * seq_eval.H[2]) +
                  seq_eval.R;

        if (S > 1e-6f && (seq_eval.innovation * seq_eval.innovation / S) <= maha_limit_sq)
        {
            apply_scalar_update(seq_eval.H, seq_eval.innovation, seq_eval.R, max_step, true);
        }
    };

    bool pair_ok[2] = {false, false};
    bool pair_i_used[2][4] = {};
    float pair_target[2] = {0.0f, 0.0f};
    float pair_var[2] = {1.0f, 1.0f};
    bool contradiction[2] = {false, false};
    int agree_with_cur[2] = {-1, -1};
    int single_kidnap_idx[2] = {-1, -1};
    bool single_kidnap_hard_proof[2] = {false, false};

    for (int ax = 0; ax < 2; ++ax)
    {
        float p_sum = 0.0f;
        float p_var = 0.0f;
        int p_n = 0;

        for (int i = 0; i < 4; ++i)
        {
            if (!evals[i].valid || evals[i].axis != ax || pair_i_used[ax][i]) continue;
            for (int j = i + 1; j < 4; ++j)
            {
                if (!evals[j].valid || evals[j].axis != ax || pair_i_used[ax][j]) continue;
                if (evals[i].wall_sign != -evals[j].wall_sign) continue;
                if (std::fabs(evals[i].cand_pos - evals[j].cand_pos) <= config.tolerance_in)
                {
                    p_sum += (evals[i].cand_pos + evals[j].cand_pos) * 0.5f;
                    p_var += 0.25f * (evals[i].R + evals[j].R);
                    p_n++;
                    pair_i_used[ax][i] = true;
                    pair_i_used[ax][j] = true;
                    filters[i]->obstacle_latched = false;
                    filters[j]->obstacle_latched = false;
                }
            }
        }

        if (p_n > 0)
        {
            pair_ok[ax] = true;
            pair_target[ax] = p_sum / static_cast<float>(p_n);
            pair_var[ax] = p_var / static_cast<float>(p_n);
        }
        else
        {
            bool has_pos = false;
            bool has_neg = false;
            for (int i = 0; i < 4; ++i)
            {
                if (!evals[i].valid || evals[i].axis != ax) continue;
                if (evals[i].wall_sign > 0) has_pos = true;
                if (evals[i].wall_sign < 0) has_neg = true;
            }
            if (has_pos && has_neg)
            {
                contradiction[ax] = true;
                float best_err = config.single_sensor_max_err;
                for (int i = 0; i < 4; ++i)
                {
                    if (!evals[i].valid || evals[i].axis != ax) continue;
                    if (!evals[i].obstacle_latched && !evals[i].center_hit && evals[i].margin_ok &&
                        std::fabs(evals[i].innovation) <= best_err)
                    {
                        best_err = std::fabs(evals[i].innovation);
                        agree_with_cur[ax] = i;
                    }
                }
            }
            else if (is_stationary)
            {
                int best_k = -1;
                int best_streak = config.kidnap_confirm_ticks - 1;
                for (int i = 0; i < 4; ++i)
                {
                    if (!evals[i].valid || evals[i].axis != ax) continue;
                    if (evals[i].center_hit) continue;
                    if (std::fabs(evals[i].innovation) < config.kidnap_threshold) continue;
                    if (evals[i].static_streak > best_streak)
                    {
                        best_streak = evals[i].static_streak;
                        best_k = i;
                    }
                }
                if (best_k >= 0)
                {
                    const RayEval& s = evals[best_k];
                    bool proof_pos_far = (s.innovation > config.kidnap_threshold) && !s.obstacle_latched &&
                                         s.wide_margin_ok && (s.confidence >= std::max(config.min_confidence, 15));
                    bool proof_opp_miss = (s.innovation < -config.kidnap_threshold) && opposing_missing_unexpectedly(best_k, s);
                    bool proof_disabled = pros::competition::is_disabled() && s.margin_ok;
                    bool proof_uncommanded = (uncommanded_motion_ticks >= 2) && s.margin_ok;
                    if (proof_pos_far || proof_opp_miss || proof_disabled || proof_uncommanded)
                    {
                        single_kidnap_idx[ax] = best_k;
                        single_kidnap_hard_proof[ax] = true;
                    }
                    else if (!s.obstacle_latched && s.margin_ok)
                    {
                        single_kidnap_idx[ax] = best_k;
                    }
                }
            }
        }
    }

    bool performed_kidnap_reset = false;

    for (int ax = 0; ax < 2; ++ax)
    {
        int& k_ticks = (ax == 0) ? kidnap_ticks_x : kidnap_ticks_y;
        float cur_ax = (ax == 0) ? ekf_x : ekf_y;

        if (pair_ok[ax])
        {
            if (std::fabs(pair_target[ax] - cur_ax) >= config.kidnap_threshold)
            {
                k_ticks++;
                int req = std::max(2, config.kidnap_confirm_ticks / 2);
                if (k_ticks >= req)
                {
                    if (ax == 0) ekf_x = pair_target[0];
                    else ekf_y = pair_target[1];
                    P[ax][ax] = std::max(pair_var[ax], 0.01f);
                    P[ax][1 - ax] = 0.0f;
                    P[1 - ax][ax] = 0.0f;
                    P[ax][2] = 0.0f;
                    P[2][ax] = 0.0f;
                    k_ticks = 0;
                    last_kidnap_ms[ax] = now;
                    performed_kidnap_reset = true;
                    for (int i = 0; i < 4; ++i)
                    {
                        filters[i]->last_expected = -1.0f;
                        if (evals[i].axis == ax) filters[i]->obstacle_latched = false;
                    }
                }
            }
            else
            {
                k_ticks = 0;
            }
        }
        else if (!contradiction[ax] && is_stationary && single_kidnap_idx[ax] >= 0)
        {
            int idx = single_kidnap_idx[ax];
            const RayEval& s = evals[idx];
            int other_ax = 1 - ax;
            bool other_confirmed = (pair_ok[other_ax] && std::fabs(pair_target[other_ax] - ((other_ax == 0) ? ekf_x : ekf_y)) >= config.kidnap_threshold) ||
                                   single_kidnap_hard_proof[other_ax] ||
                                   (last_kidnap_ms[other_ax] != 0 && (now - last_kidnap_ms[other_ax]) <= 600);
            bool other_soft = (single_kidnap_idx[other_ax] >= 0 && !evals[single_kidnap_idx[other_ax]].obstacle_latched && !s.obstacle_latched);

            if (single_kidnap_hard_proof[ax] || other_confirmed || other_soft)
            {
                k_ticks++;
                if (k_ticks >= config.kidnap_confirm_ticks)
                {
                    if (ax == 0) ekf_x = s.cand_pos;
                    else ekf_y = s.cand_pos;
                    P[ax][ax] = std::max(s.R, 0.02f);
                    P[ax][1 - ax] = 0.0f;
                    P[1 - ax][ax] = 0.0f;
                    P[ax][2] = 0.0f;
                    P[2][ax] = 0.0f;
                    k_ticks = 0;
                    last_kidnap_ms[ax] = now;
                    performed_kidnap_reset = true;
                    for (int i = 0; i < 4; ++i)
                    {
                        filters[i]->last_expected = -1.0f;
                        if (evals[i].axis == ax) filters[i]->obstacle_latched = false;
                    }
                }
            }
            else
            {
                k_ticks = 0;
            }
        }
        else
        {
            k_ticks = 0;
        }
    }

    if (!performed_kidnap_reset)
    {
        float max_xy = is_stationary ? 0.25f : 0.15f;
        float max_step[3] = {max_xy, max_xy, 0.35f * DEG_TO_RAD};

        for (int ax = 0; ax < 2; ++ax)
        {
            if (pair_ok[ax])
            {
                for (int i = 0; i < 4; ++i)
                {
                    if (pair_i_used[ax][i])
                    {
                        try_ekf_fusion(i, 16.0f, -1.0f, true, max_step);
                    }
                }
            }
            else if (contradiction[ax])
            {
                int ok_idx = agree_with_cur[ax];
                if (ok_idx >= 0 && evals[ok_idx].stable_streak >= 2)
                {
                    try_ekf_fusion(ok_idx, 9.0f, config.single_sensor_max_err, true, max_step);
                }
            }
            else
            {
                for (int i = 0; i < 4; ++i)
                {
                    if (!evals[i].valid || evals[i].axis != ax) continue;
                    if (evals[i].obstacle_latched || evals[i].stable_streak < 2 || !evals[i].margin_ok || evals[i].center_hit) continue;
                    try_ekf_fusion(i, 9.0f, config.single_sensor_max_err, true, max_step);
                }
            }
        }
    }

    {
        float H_imu[3] = {0.0f, 0.0f, 1.0f};
        float imu_inn = wrap_rad(snap_theta * DEG_TO_RAD - ekf_theta);
        float max_imu_step[3] = {0.0f, 0.0f, 1.0f};
        apply_scalar_update(H_imu, imu_inn, (0.65f * DEG_TO_RAD) * (0.65f * DEG_TO_RAD), max_imu_step, false);
    }

    float dx_chassis = ekf_x - snap_x;
    float dy_chassis = ekf_y - snap_y;

    if (std::fabs(dx_chassis) >= 0.015f || std::fabs(dy_chassis) >= 0.015f || performed_kidnap_reset)
    {
        ez::pose latest = chassis->getPose();
        float final_x = static_cast<float>(latest.x) + dx_chassis;
        float final_y = static_cast<float>(latest.y) + dy_chassis;
        chassis->odom_xy_set(final_x, final_y);
        ekf_x = final_x;
        ekf_y = final_y;
        prev_x = final_x;
        prev_y = final_y;
    }

    cycle_mutex.give();
}

void Localization::reset_pose(float x, float y, float theta)
{
    cycle_mutex.take(TIMEOUT_MAX);
    if (chassis != nullptr)
    {
        chassis->odom_xyt_set(x, y, theta);
    }
    ekf_x = x;
    ekf_y = y;
    ekf_theta = wrap_rad(theta * DEG_TO_RAD);
    prev_x = x;
    prev_y = y;
    prev_heading = theta;
    prev_time = pros::millis();
    has_prev = true;
    init_covariance(4.0f, (0.75f * DEG_TO_RAD) * (0.75f * DEG_TO_RAD));
    filt_vx = 0.0f;
    filt_vy = 0.0f;
    filt_omega = 0.0f;
    kidnap_ticks_x = 0;
    kidnap_ticks_y = 0;
    uncommanded_motion_ticks = 0;
    last_kidnap_ms[0] = 0;
    last_kidnap_ms[1] = 0;
    filter_front.reset_tracking();
    filter_back.reset_tracking();
    filter_left.reset_tracking();
    filter_right.reset_tracking();
    cycle_mutex.give();
}

}
