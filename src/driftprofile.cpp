#include "driftprofile.hpp"
//#include "adaptivePP.hpp"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cctype>
#include <cstdlib>

namespace {

constexpr float RAD_TO_DEG = 180.0f / static_cast<float>(M_PI);
constexpr float DEG_TO_RAD = static_cast<float>(M_PI) / 180.0f;
constexpr float NOMINAL_DT_MS = 10.0f;

struct PoseF {
    float x;
    float y;
    float theta;
};

PoseF toPoseF(const ez::pose& p)
{
    return {static_cast<float>(p.x), static_cast<float>(p.y), static_cast<float>(p.theta)};
}

float wrapAngle180(float angle)
{
    angle -= 360.0f * static_cast<int>(angle / 360.0f);
    if (angle > 180.0f) angle -= 360.0f;
    else if (angle <= -180.0f) angle += 360.0f;
    return angle;
}

float headingError(float target, float current)
{
    return wrapAngle180(target - current);
}

float compassHeading(float dx, float dy)
{
    return std::atan2(dx, dy) * RAD_TO_DEG;
}

}

void DriftChassis::attach_localizer(KalmanFilter::Localization* loc)
{
    this->localizerPtr = loc;
    if (this->localizerPtr != nullptr)
    {
        this->localizerPtr->set_alignment(this->alignmentMode.load());
    }
}

void DriftChassis::set_alignment(Alignment mode)
{
    this->alignmentMode.store(mode);
    if (this->localizerPtr != nullptr)
    {
        this->localizerPtr->set_alignment(mode);
        if (mode == FIELD_CENTERED && this->calibrated.load())
        {
            this->localizerPtr->update();
            this->localizerPtr->start_task();
        }
    }
}

Alignment DriftChassis::get_alignment() const
{
    return this->alignmentMode.load();
}

void DriftChassis::calibrate(bool calibrateImu)
{
    if (calibrateImu)
    {
        this->initialize();
    }
    this->calibrated.store(true);
    if (this->alignmentMode.load() == FIELD_CENTERED && this->localizerPtr != nullptr)
    {
        this->localizerPtr->request_initial_lock();
        this->localizerPtr->update();
        this->localizerPtr->start_task();
    }
}

ez::pose DriftChassis::getPose(bool radians) const
{
    ez::pose p = const_cast<DriftChassis*>(this)->odom_pose_get();
    if (radians)
    {
        p.theta *= static_cast<double>(DEG_TO_RAD);
    }
    return p;
}

void DriftChassis::setPose(float x, float y, float theta, bool radians)
{
    float degTheta = radians ? (theta * RAD_TO_DEG) : theta;
    if (this->localizerPtr != nullptr && this->calibrated.load())
    {
        this->localizerPtr->reset_pose(x, y, degTheta);
        if (this->alignmentMode.load() == FIELD_CENTERED)
        {
            this->localizerPtr->request_initial_lock();
            this->localizerPtr->update();
            this->localizerPtr->start_task();
        }
    }
    else
    {
        this->odom_xyt_set(static_cast<double>(x), static_cast<double>(y), static_cast<double>(degTheta));
    }
}

void DriftChassis::setPose(ez::pose pose, bool radians)
{
    this->setPose(static_cast<float>(pose.x), static_cast<float>(pose.y), static_cast<float>(pose.theta), radians);
}

void DriftChassis::tank(int left, int right, bool disableDrive)
{
    (void)disableDrive;
    this->drive_set(left, right);
}

void DriftChassis::setBrakeMode(pros::motor_brake_mode_e_t mode)
{
    this->drive_brake_set(mode);
}

bool DriftChassis::isOmniWheels() const
{
    switch (this->driftConfig.mode)
    {
        case DriftMode::AlwaysDrift:
            return true;
        case DriftMode::AlwaysLemLib:
            return false;
        default:
            return this->driftConfig.horizontalDrift < this->driftConfig.omniDriftThreshold;
    }
}

void DriftChassis::moveToPoint(float x, float y, int timeout, MoveToPointParams params, bool async)
{
    this->waitUntilDone();
    uint32_t safeTimeout = static_cast<uint32_t>(std::max(timeout, 1));
    uint32_t deadline = pros::millis() + safeTimeout;
    if (deadline == 0) deadline = 1;
    this->ezMotionDeadlineMs.store(deadline);

    ez::odom imov;
    imov.target = {static_cast<double>(x), static_cast<double>(y), ez::ANGLE_NOT_SET};
    imov.drive_direction = params.forwards ? ez::fwd : ez::rev;
    imov.max_xy_speed = std::clamp(static_cast<int>(std::fabs(params.maxSpeed) + 0.5f), 0, 127);
    this->pid_odom_ptp_set(imov);

    if (!async)
    {
        this->waitUntilDone();
    }
}

void DriftChassis::moveToPoint(okapi::QLength x, okapi::QLength y, int timeout, MoveToPointParams params, bool async)
{
    this->moveToPoint(to_in_f(x), to_in_f(y), timeout, params, async);
}

void DriftChassis::moveToPose(float x, float y, float theta, int timeout, MoveToPoseParams params, bool async)
{
    this->waitUntilDone();
    uint32_t safeTimeout = static_cast<uint32_t>(std::max(timeout, 1));
    uint32_t deadline = pros::millis() + safeTimeout;
    if (deadline == 0) deadline = 1;
    this->ezMotionDeadlineMs.store(deadline);

    ez::odom imov;
    imov.target = {static_cast<double>(x), static_cast<double>(y), static_cast<double>(theta)};
    imov.drive_direction = params.forwards ? ez::fwd : ez::rev;
    imov.max_xy_speed = std::clamp(static_cast<int>(std::fabs(params.maxSpeed) + 0.5f), 0, 127);
    imov.turn_behavior = ez::shortest;
    this->pid_odom_boomerang_set(imov);

    if (!async)
    {
        this->waitUntilDone();
    }
}

void DriftChassis::moveToPose(okapi::QLength x, okapi::QLength y, float theta, int timeout, MoveToPoseParams params, bool async)
{
    this->moveToPose(to_in_f(x), to_in_f(y), theta, timeout, params, async);
}

void DriftChassis::turnToHeading(float theta, int timeout, int maxSpeed, bool async)
{
    this->waitUntilDone();
    uint32_t safeTimeout = static_cast<uint32_t>(std::max(timeout, 1));
    uint32_t deadline = pros::millis() + safeTimeout;
    if (deadline == 0) deadline = 1;
    this->ezMotionDeadlineMs.store(deadline);

    this->pid_turn_set(static_cast<double>(theta), std::clamp(std::abs(maxSpeed), 0, 127), ez::shortest);

    if (!async)
    {
        this->waitUntilDone();
    }
}

void DriftChassis::turnToPoint(float x, float y, int timeout, bool forwards, int maxSpeed, bool async)
{
    this->waitUntilDone();
    uint32_t safeTimeout = static_cast<uint32_t>(std::max(timeout, 1));
    uint32_t deadline = pros::millis() + safeTimeout;
    if (deadline == 0) deadline = 1;
    this->ezMotionDeadlineMs.store(deadline);

    this->pid_turn_set(
        {static_cast<double>(x), static_cast<double>(y)},
        forwards ? ez::fwd : ez::rev,
        std::clamp(std::abs(maxSpeed), 0, 127),
        ez::shortest
    );

    if (!async)
    {
        this->waitUntilDone();
    }
}

void DriftChassis::turnToPoint(okapi::QLength x, okapi::QLength y, int timeout, bool forwards, int maxSpeed, bool async)
{
    this->turnToPoint(to_in_f(x), to_in_f(y), timeout, forwards, maxSpeed, async);
}

void DriftChassis::move_to_point(float x, float y, int timeout, MoveToPointParams params, bool async)
{
    while (this->driftActive.load())
    {
        pros::delay(10);
    }
    this->moveToPoint(x, y, timeout, params, async);
}

void DriftChassis::move_to_point(std::initializer_list<DriftWaypoint> waypoints, int timeout, bool async)
{
    std::vector<DriftWaypoint> vec(waypoints);
    this->move_to_point(vec, timeout, async);
}

void DriftChassis::move_to_point(const std::vector<DriftWaypoint>& waypoints, int timeout, bool async)
{
    if (waypoints.empty()) return;

    int safeTimeout = std::max(timeout, 1);

    this->waitUntilDone();

    if (this->driftTaskPtr != nullptr)
    {
        delete this->driftTaskPtr;
        this->driftTaskPtr = nullptr;
    }

    this->cancelRequested.store(false);
    this->driftActive.store(true);

    if (async)
    {
        std::vector<DriftWaypoint> wpCopy = waypoints;
        this->driftTaskPtr = new pros::Task([this, wpCopy, safeTimeout]()
            {
                this->run_path(wpCopy, safeTimeout);
            }
        );
        return;
    }

    this->run_path(waypoints, safeTimeout);
}

void DriftChassis::follow_path(std::initializer_list<DriftWaypoint> waypoints, int timeout, bool async)
{
    this->move_to_point(waypoints, timeout, async);
}

void DriftChassis::follow_path(const std::vector<DriftWaypoint>& waypoints, int timeout, bool async)
{
    this->move_to_point(waypoints, timeout, async);
}

void DriftChassis::follow_path(const char* filename, int timeout, bool async, bool reverse)
{
    if (filename == nullptr) return;
    this->follow_path(std::string(filename), timeout, async, reverse);
}

void DriftChassis::follow_path(const std::string& filename, int timeout, bool async, bool reverse)
{
    if (this->is_ez_path_file(filename))
    {
        this->ez_follow_path(filename, timeout, async, false);
        return;
    }

    std::vector<RamsetePoint> points = this->load_path(filename);
    if (points.empty()) return;

    int safeTimeout = std::max(timeout, 1);

    this->waitUntilDone();

    if (this->driftTaskPtr != nullptr)
    {
        delete this->driftTaskPtr;
        this->driftTaskPtr = nullptr;
    }

    this->cancelRequested.store(false);
    this->driftActive.store(true);

    if (async)
    {
        this->driftTaskPtr = new pros::Task([this, points, safeTimeout, reverse]()
            {
                this->run_path(points, safeTimeout, reverse);
            }
        );
        return;
    }

    this->run_path(points, safeTimeout, reverse);
}

void DriftChassis::follow_path_all(const std::vector<std::string>& files, bool async, int timeoutPerPath)
{
    if (files.empty()) return;

    int safeTimeout = std::max(timeoutPerPath, 1);

    this->waitUntilDone();

    if (this->driftTaskPtr != nullptr)
    {
        delete this->driftTaskPtr;
        this->driftTaskPtr = nullptr;
    }

    this->chainFiles = files;
    this->currentChainIndex.store(0);
    this->stopAtNextPathRequested.store(false);
    for (auto& act : this->pathActions)
    {
        act.executed = false;
    }

    this->cancelRequested.store(false);
    this->driftActive.store(true);

    if (async)
    {
        this->driftTaskPtr = new pros::Task([this, safeTimeout]()
            {
                this->run_path_chain(safeTimeout);
            }
        );
        return;
    }

    this->run_path_chain(safeTimeout);
}

void DriftChassis::follow_path_all(std::initializer_list<std::string> files, bool async, int timeoutPerPath)
{
    std::vector<std::string> vec(files);
    this->follow_path_all(vec, async, timeoutPerPath);
}

void DriftChassis::follow_path_all(std::initializer_list<const char*> files, bool async, int timeoutPerPath)
{
    std::vector<std::string> vec;
    vec.reserve(files.size());
    for (const char* f : files)
    {
        if (f != nullptr) vec.emplace_back(f);
    }
    this->follow_path_all(vec, async, timeoutPerPath);
}

void DriftChassis::stop_at_next_path()
{
    this->stopAtNextPathRequested.store(true);
}

void DriftChassis::resume_path_all(bool async, int timeoutPerPath)
{
    if (this->chainFiles.empty()) return;
    int curr = this->currentChainIndex.load();
    if (curr >= static_cast<int>(this->chainFiles.size())) return;

    int safeTimeout = std::max(timeoutPerPath, 1);

    this->waitUntilDone();

    if (this->driftTaskPtr != nullptr)
    {
        delete this->driftTaskPtr;
        this->driftTaskPtr = nullptr;
    }

    this->stopAtNextPathRequested.store(false);
    this->cancelRequested.store(false);
    this->driftActive.store(true);

    if (async)
    {
        this->driftTaskPtr = new pros::Task([this, safeTimeout]()
            {
                this->run_path_chain(safeTimeout);
            }
        );
        return;
    }

    this->run_path_chain(safeTimeout);
}

int DriftChassis::get_current_path_index() const
{
    return this->currentChainIndex.load();
}

int DriftChassis::get_total_path_count() const
{
    return static_cast<int>(this->chainFiles.size());
}

void DriftChassis::skip_to_path(int index)
{
    if (index >= 0 && index < static_cast<int>(this->chainFiles.size()))
    {
        this->currentChainIndex.store(index);
    }
}

void DriftChassis::on_path_start(std::function<void(int index, const std::string& filename)> callback)
{
    this->onPathStartCb = callback;
}

void DriftChassis::on_path_complete(std::function<void(int index, const std::string& filename)> callback)
{
    this->onPathCompleteCb = callback;
}

void DriftChassis::on_waypoint_hit(std::function<void(int pathIndex, size_t pointIndex, const RamsetePoint& pt)> callback)
{
    this->onWaypointHitCb = callback;
}

void DriftChassis::add_waypoint_action(int pathIndex, float distanceInches, std::function<void()> action)
{
    if (!action) return;
    this->pathActions.push_back({pathIndex, distanceInches, 0, false, action, false});
}

void DriftChassis::add_point_action(int pathIndex, size_t pointIndex, std::function<void()> action)
{
    if (!action) return;
    this->pathActions.push_back({pathIndex, 0.0f, pointIndex, true, action, false});
}

void DriftChassis::add_path_start_action(int pathIndex, std::function<void()> action)
{
    if (!action) return;
    this->pathActions.push_back({pathIndex, 0.0f, 0, false, action, false});
}

void DriftChassis::clear_path_actions()
{
    this->pathActions.clear();
    this->onPathStartCb = nullptr;
    this->onPathCompleteCb = nullptr;
    this->onWaypointHitCb = nullptr;
}

void DriftChassis::run_path_chain(int timeoutPerPath)
{
    while (!this->cancelRequested.load())
    {
        int idx = this->currentChainIndex.load();
        if (idx < 0 || idx >= static_cast<int>(this->chainFiles.size()))
        {
            break;
        }

        std::string filename = this->chainFiles[idx];
        bool isEz = this->is_ez_path_file(filename);
        EzLoadedPath ezPath;
        std::vector<RamsetePoint> points;
        if (isEz)
        {
            ezPath = this->load_ez_path(filename);
            if (ezPath.waypoints.empty())
            {
                this->currentChainIndex.store(idx + 1);
                continue;
            }
        }
        else
        {
            points = this->load_path(filename);
            if (points.empty())
            {
                this->currentChainIndex.store(idx + 1);
                continue;
            }
        }

        if (this->onPathStartCb)
        {
            this->onPathStartCb(idx, filename);
        }

        for (auto& act : this->pathActions)
        {
            if (act.pathIndex == idx && !act.executed && act.triggerDistance <= 0.01f && !act.byPointIndex)
            {
                act.executed = true;
                act.action();
            }
        }

        bool isLast = (idx + 1 >= static_cast<int>(this->chainFiles.size()));
        if (isEz)
        {
            this->execute_ez_loaded_path(ezPath, timeoutPerPath, idx, isLast, false);
        }
        else
        {
            this->execute_single_chain_path(points, timeoutPerPath, false, idx, isLast);
        }

        if (this->onPathCompleteCb)
        {
            this->onPathCompleteCb(idx, filename);
        }

        int nextIdx = idx + 1;
        this->currentChainIndex.store(nextIdx);

        if (this->stopAtNextPathRequested.load())
        {
            this->stopAtNextPathRequested.store(false);
            break;
        }
    }

    this->setBrakeMode(pros::E_MOTOR_BRAKE_BRAKE);
    this->tank(0, 0, true);
    this->driftActive.store(false);
}

void DriftChassis::pid_follow_path(std::initializer_list<DriftWaypoint> waypoints, int timeout, bool async)
{
    std::vector<DriftWaypoint> vec(waypoints);
    this->pid_follow_path(vec, timeout, async);
}

void DriftChassis::pid_follow_path(const std::vector<DriftWaypoint>& waypoints, int timeout, bool async)
{
    if (waypoints.empty()) return;

    int safeTimeout = std::max(timeout, 1);

    this->waitUntilDone();

    if (this->driftTaskPtr != nullptr)
    {
        delete this->driftTaskPtr;
        this->driftTaskPtr = nullptr;
    }

    this->cancelRequested.store(false);
    this->driftActive.store(true);

    if (async)
    {
        std::vector<DriftWaypoint> wpCopy = waypoints;
        this->driftTaskPtr = new pros::Task([this, wpCopy, safeTimeout]()
            {
                this->run_pid_path(wpCopy, safeTimeout);
            }
        );
        return;
    }

    this->run_pid_path(waypoints, safeTimeout);
}

void DriftChassis::run_path(const std::vector<DriftWaypoint>& waypoints, int timeout)
{
    if (this->isOmniWheels())
    {
        this->follow_drift_path(waypoints, timeout);
    }
    else
    {
        this->run_lemlib_fallback(waypoints, timeout);
    }
    this->driftActive.store(false);
}

void DriftChassis::run_pid_path(const std::vector<DriftWaypoint>& waypoints, int timeout)
{
    this->follow_pid_path(waypoints, timeout);
    this->driftActive.store(false);
}

void DriftChassis::run_path(const std::vector<RamsetePoint>& points, int timeout, bool reverse)
{
    this->follow_path(points, timeout, reverse);
    this->driftActive.store(false);
}

void DriftChassis::drive_forward(float distance, int velocity, bool reverse, double slew, int timeout, bool async)
{
    int safeTimeout = std::max(timeout, 1);

    this->waitUntilDone();

    if (this->driftTaskPtr != nullptr)
    {
        delete this->driftTaskPtr;
        this->driftTaskPtr = nullptr;
    }

    this->cancelRequested.store(false);
    this->driftActive.store(true);

    if (async)
    {
        this->driftTaskPtr = new pros::Task([this, distance, velocity, reverse, slew, safeTimeout]()
            {
                this->run_drive_forward(distance, velocity, reverse, slew, safeTimeout);
            }
        );
        return;
    }

    this->run_drive_forward(distance, velocity, reverse, slew, safeTimeout);
}

void DriftChassis::drive_forward(okapi::QLength distance, int velocity, bool reverse, double slew, int timeout, bool async)
{
    this->drive_forward(to_in_f(distance), velocity, reverse, slew, timeout, async);
}

void DriftChassis::run_lemlib_fallback(const std::vector<DriftWaypoint>& waypoints, int timeout)
{
    const uint32_t start = pros::millis();
    const uint32_t budget = static_cast<uint32_t>(std::max(timeout, 1));

    for (size_t i = 0; i < waypoints.size(); ++i)
    {
        if (this->cancelRequested.load()) break;

        uint32_t elapsed = pros::millis() - start;
        if (elapsed >= budget) break;

        uint32_t remaining = budget - elapsed;
        uint32_t segTimeout = remaining / static_cast<uint32_t>(waypoints.size() - i);
        segTimeout = std::max<uint32_t>(segTimeout, 250);
        segTimeout = std::min<uint32_t>(segTimeout, remaining);

        const DriftWaypoint& wp = waypoints[i];
        bool isLast = (i + 1 >= waypoints.size());
        bool directionChange = !isLast && (wp.reverse != waypoints[i + 1].reverse);
        bool chainThis = wp.chained && !isLast && !directionChange;
        int maxSpd = std::clamp(std::abs(wp.maxSpeed), 0, 127);

        ez::odom imov;
        imov.drive_direction = wp.reverse ? ez::rev : ez::fwd;
        imov.max_xy_speed = maxSpd;
        imov.turn_behavior = ez::shortest;

        if (isLast && wp.hasTheta)
        {
            imov.target = {static_cast<double>(wp.target.x), static_cast<double>(wp.target.y), static_cast<double>(wp.theta)};
            this->pid_odom_boomerang_set(imov);
        }
        else
        {
            imov.target = {static_cast<double>(wp.target.x), static_cast<double>(wp.target.y), ez::ANGLE_NOT_SET};
            this->pid_odom_ptp_set(imov);
        }

        uint32_t segStart = pros::millis();
        float earlyRange = std::max(wp.exitRange, 0.0f);
        while (!this->cancelRequested.load() && this->drive_mode_get() != ez::DISABLE)
        {
            if (pros::millis() - segStart >= segTimeout)
            {
                this->drive_mode_set(ez::DISABLE);
                break;
            }
            if (chainThis)
            {
                PoseF pose = toPoseF(this->getPose());
                if (std::hypot(wp.target.x - pose.x, wp.target.y - pose.y) <= earlyRange)
                {
                    break;
                }
            }
            pros::delay(10);
        }

        if (this->cancelRequested.load())
        {
            this->drive_mode_set(ez::DISABLE);
            break;
        }
    }

    this->drive_mode_set(ez::DISABLE);
}

void DriftChassis::follow_pid_path(const std::vector<DriftWaypoint>& waypoints, int timeout)
{
    if (waypoints.empty()) return;

    this->driftActive.store(true);

    const DriftConfig cfg = this->driftConfig;
    const float settleRadius = std::max(cfg.settleRadius, 0.25f);
    const float closeRadius = std::max(cfg.closeRadius, settleRadius + 0.5f);

    constexpr float latKp = 11.3f;
    constexpr float latKi = 0.08f;
    constexpr float latKd = 50.0f;
    constexpr float angKp = 4.5f;
    constexpr float angKi = 0.03f;
    constexpr float angKd = 29.7f;

    this->setBrakeMode(pros::E_MOTOR_BRAKE_COAST);

    const uint32_t start = pros::millis();
    const uint32_t budget = static_cast<uint32_t>(std::max(timeout, 1));
    uint32_t prevTime = start;

    PoseF startPose = toPoseF(this->getPose());
    float handoffX = startPose.x;
    float handoffY = startPose.y;

    size_t idx = 0;
    bool wpInit = false;
    bool posSettled = false;
    bool headingLocked = false;
    float lockedRobotHeading = startPose.theta;

    float prevLatError = 0.0f;
    float filteredLatDeriv = 0.0f;
    float latIntegral = 0.0f;

    float prevRobotHeading = startPose.theta;
    float filteredAngDeriv = 0.0f;
    float angIntegral = 0.0f;

    float prevThrottle = 0.0f;
    int settleTicks = 0;
    uint32_t wpStartMs = start;

    while (idx < waypoints.size() && !this->cancelRequested.load())
    {
        uint32_t now = pros::millis();
        if (now - start >= budget) break;

        float dtMs = static_cast<float>(now - prevTime);
        if (dtMs < 1.0f) dtMs = NOMINAL_DT_MS;
        prevTime = now;
        float dtScale = std::clamp(dtMs / NOMINAL_DT_MS, 0.5f, 3.0f);
        float dtSec = dtMs / 1000.0f;

        const DriftWaypoint& wp = waypoints[idx];
        PoseF pose = toPoseF(this->getPose());

        float dx = wp.target.x - pose.x;
        float dy = wp.target.y - pose.y;
        float dist = std::hypot(dx, dy);

        bool isLast = (idx + 1 >= waypoints.size());
        bool directionChange = !isLast && (wp.reverse != waypoints[idx + 1].reverse);
        bool isChained = wp.chained && !isLast && !directionChange;

        float maxSpd = static_cast<float>(std::clamp(std::abs(wp.maxSpeed), 0, 127));
        float minSpd = std::min(static_cast<float>(std::clamp(wp.minSpeed, 0, 127)), maxSpd);
        float activeSettleRadius = isLast ? std::min(settleRadius, 0.50f) : settleRadius;
        float effectiveExitRange = std::max(wp.exitRange, activeSettleRadius);

        float travelX = wp.target.x - handoffX;
        float travelY = wp.target.y - handoffY;
        float travelLen = std::hypot(travelX, travelY);

        float alongSegment = dist;
        if (travelLen > 0.1f)
        {
            alongSegment = (dx * travelX + dy * travelY) / travelLen;
        }

        float currentTravel = wp.reverse ? wrapAngle180(pose.theta + 180.0f) : pose.theta;
        float angleToPt = compassHeading(dx, dy);
        float ptHeadingErr = headingError(angleToPt, currentTravel);
        float cosProj = std::cos(ptHeadingErr * DEG_TO_RAD);
        float latError = dist * cosProj;

        if (!wpInit)
        {
            wpInit = true;
            posSettled = (dist <= activeSettleRadius);
            headingLocked = false;
            lockedRobotHeading = pose.theta;
            prevLatError = latError;
            filteredLatDeriv = 0.0f;
            latIntegral = 0.0f;
            prevRobotHeading = pose.theta;
            filteredAngDeriv = 0.0f;
            angIntegral = 0.0f;
            settleTicks = 0;
            wpStartMs = now;
        }

        if (isChained)
        {
            if (dist <= effectiveExitRange || (travelLen > effectiveExitRange && alongSegment <= effectiveExitRange))
            {
                handoffX = pose.x;
                handoffY = pose.y;
                idx++;
                wpInit = false;
                continue;
            }
        }

        float rawLatDeriv = (latError - prevLatError) / dtScale;
        prevLatError = latError;
        filteredLatDeriv = 0.40f * rawLatDeriv + 0.60f * filteredLatDeriv;

        if (!isChained && std::fabs(latError) < 3.0f)
        {
            latIntegral += latError * dtSec;
        }
        else
        {
            latIntegral = 0.0f;
        }
        latIntegral = std::clamp(latIntegral, -20.0f, 20.0f);

        if (!isChained)
        {
            if (dist <= activeSettleRadius)
            {
                posSettled = true;
            }
            else if (dist > activeSettleRadius + 0.25f)
            {
                posSettled = false;
            }
        }

        float signedLatOut = 0.0f;
        if (isChained || !posSettled)
        {
            float rawLatOut = (latKp * latError) + (latKi * latIntegral) + (latKd * filteredLatDeriv);

            if (isChained)
            {
                if (cosProj >= 0.0f)
                {
                    rawLatOut = std::clamp(rawLatOut, minSpd, maxSpd);
                }
                else
                {
                    rawLatOut = std::clamp(rawLatOut, -maxSpd, maxSpd);
                }

                float activeSlew = (wp.slew >= 0.0) ? static_cast<float>(wp.slew) : cfg.maxSlewPerTick;
                if (activeSlew > 0.0f)
                {
                    float effectiveUpSlew = (travelLen > 0.1f && travelLen < 24.0f) ? std::max(activeSlew, 18.0f) : activeSlew;
                    float upLimit = prevThrottle + effectiveUpSlew * dtScale;
                    float downLimit = prevThrottle - (activeSlew * 0.85f * dtScale);
                    rawLatOut = std::clamp(rawLatOut, downLimit, upLimit);
                }
                prevThrottle = rawLatOut;
            }
            else if (isLast)
            {
                float maxDecel = (wp.decelRate > 0.0) ? static_cast<float>(wp.decelRate) : (cfg.maxSlewPerTick * 1.5f);
                maxDecel = std::max(maxDecel, 0.5f);
                float maxAccel = (travelLen > 0.1f && travelLen < 24.0f) ? std::max(cfg.maxSlewPerTick, 18.0f) : std::max(cfg.maxSlewPerTick, 14.0f);

                float decelFloor = std::min(std::max(cfg.decelFloor, 18.0f), maxSpd);
                float refSpeed = std::max(std::fabs(prevThrottle), maxSpd * 0.65f);
                float ticksNeeded = std::max(0.0f, refSpeed - decelFloor) / maxDecel;
                float decelRampDist = settleRadius + ticksNeeded * 0.22f * (maxSpd / 127.0f);

                float speedCap = maxSpd;
                if (dist <= decelRampDist && dist > closeRadius)
                {
                    float ratio = std::clamp((dist - settleRadius) / std::max(decelRampDist - settleRadius, 0.5f), 0.0f, 1.0f);
                    speedCap = std::clamp(decelFloor + (maxSpd - decelFloor) * ratio, decelFloor, maxSpd);
                }
                rawLatOut = std::clamp(rawLatOut, -speedCap, speedCap);

                float prevMag = std::fabs(prevThrottle);
                float rawMag = std::fabs(rawLatOut);
                bool sameSign = (rawLatOut * prevThrottle >= 0.0f);

                if (sameSign)
                {
                    if (rawMag > prevMag)
                    {
                        float allowedMag = prevMag + maxAccel * dtScale;
                        if (rawMag > allowedMag)
                        {
                            rawLatOut = (rawLatOut >= 0.0f) ? allowedMag : -allowedMag;
                        }
                    }
                    else if (dist > settleRadius * 1.5f)
                    {
                        float allowedMag = std::max(0.0f, prevMag - maxDecel * dtScale);
                        if (rawMag < allowedMag)
                        {
                            rawLatOut = (rawLatOut >= 0.0f) ? allowedMag : -allowedMag;
                        }
                    }
                }
                else if (dist > settleRadius * 1.5f && prevMag > maxDecel * dtScale)
                {
                    float allowedMag = prevMag - maxDecel * dtScale;
                    rawLatOut = (prevThrottle >= 0.0f) ? allowedMag : -allowedMag;
                }

                prevThrottle = rawLatOut;

                if (dist > std::max(activeSettleRadius, 0.85f) && std::fabs(rawLatOut) < 16.0f)
                {
                    rawLatOut = (rawLatOut >= 0.0f) ? 16.0f : -16.0f;
                }
            }
            else
            {
                rawLatOut = std::clamp(rawLatOut, -maxSpd, maxSpd);

                float activeSlew = (wp.slew >= 0.0) ? static_cast<float>(wp.slew) : cfg.maxSlewPerTick;
                if (activeSlew > 0.0f)
                {
                    float effectiveUpSlew = (travelLen > 0.1f && travelLen < 24.0f) ? std::max(activeSlew, 18.0f) : activeSlew;
                    float upLimit = prevThrottle + effectiveUpSlew * dtScale;
                    float downLimit = prevThrottle - (activeSlew * 1.60f * dtScale);
                    if (dist > closeRadius)
                    {
                        rawLatOut = std::clamp(rawLatOut, downLimit, upLimit);
                    }
                    else
                    {
                        rawLatOut = std::min(rawLatOut, upLimit);
                    }
                }
                prevThrottle = rawLatOut;

                if (dist > std::max(activeSettleRadius, 0.85f) && std::fabs(rawLatOut) < 16.0f)
                {
                    rawLatOut = (rawLatOut >= 0.0f) ? 16.0f : -16.0f;
                }
            }

            signedLatOut = wp.reverse ? -rawLatOut : rawLatOut;
        }
        else
        {
            prevThrottle = 0.0f;
        }

        float approachTravelH = (!isChained && cosProj < -0.15f) ? wrapAngle180(angleToPt + 180.0f) : angleToPt;
        float approachRobotH = wp.reverse ? wrapAngle180(approachTravelH + 180.0f) : approachTravelH;

        float targetRobotHeading = pose.theta;
        if (!isChained && wp.hasTheta)
        {
            if (posSettled || dist <= 2.5f)
            {
                targetRobotHeading = wp.theta;
            }
            else if (dist < 5.0f)
            {
                float blend = std::clamp((5.0f - dist) / 2.5f, 0.0f, 1.0f);
                targetRobotHeading = wrapAngle180(approachRobotH + blend * headingError(wp.theta, approachRobotH));
            }
            else
            {
                targetRobotHeading = approachRobotH;
            }
        }
        else if (isChained || (!posSettled && dist > settleRadius))
        {
            if (dist <= 3.5f)
            {
                if (!headingLocked)
                {
                    headingLocked = true;
                    lockedRobotHeading = (std::fabs(headingError(approachRobotH, pose.theta)) < 40.0f) ? approachRobotH : pose.theta;
                }
                targetRobotHeading = lockedRobotHeading;
            }
            else
            {
                headingLocked = false;
                targetRobotHeading = approachRobotH;
            }
        }

        float angErr = headingError(targetRobotHeading, pose.theta);
        float rawAngDeriv = -wrapAngle180(pose.theta - prevRobotHeading) / dtScale;
        prevRobotHeading = pose.theta;
        filteredAngDeriv = 0.35f * rawAngDeriv + 0.65f * filteredAngDeriv;

        if (std::fabs(angErr) < 3.5f)
        {
            angIntegral += angErr * dtSec;
        }
        else
        {
            angIntegral = 0.0f;
        }
        angIntegral = std::clamp(angIntegral, -20.0f, 20.0f);

        float turnOut = 0.0f;
        if (isChained || wp.hasTheta || !posSettled)
        {
            turnOut = (angKp * angErr) + (angKi * angIntegral) + (angKd * filteredAngDeriv);
            turnOut = std::clamp(turnOut, -cfg.maxTurn, cfg.maxTurn);

            if (!isChained && wp.hasTheta && posSettled && std::fabs(angErr) > 1.2f && std::fabs(turnOut) < 14.0f)
            {
                turnOut = (angErr >= 0.0f) ? 14.0f : -14.0f;
            }
        }

        if (isChained || !posSettled)
        {
            float absPtAngErr = std::fabs(headingError(approachRobotH, pose.theta));
            if (dist > 4.0f && absPtAngErr >= 80.0f)
            {
                signedLatOut = 0.0f;
                prevThrottle = 0.0f;
                if (std::fabs(turnOut) < 18.0f)
                {
                    turnOut = (angErr >= 0.0f) ? 18.0f : -18.0f;
                }
            }
            else if (dist > 4.0f && absPtAngErr > 25.0f)
            {
                float cosScale = std::max(0.25f, std::cos(absPtAngErr * DEG_TO_RAD));
                signedLatOut *= cosScale;
                if (isChained && std::fabs(signedLatOut) < minSpd * 0.5f)
                {
                    float minSigned = minSpd * 0.5f;
                    signedLatOut = wp.reverse ? -minSigned : minSigned;
                }
            }
        }

        if (!isChained)
        {
            bool velSettled = !isLast || (std::fabs(filteredLatDeriv) < 0.06f);
            bool angleDone = !wp.hasTheta || (std::fabs(headingError(wp.theta, pose.theta)) <= 1.5f);
            bool passedNoTheta = !wp.hasTheta && !isLast && (travelLen > closeRadius && alongSegment <= 0.15f);

            if ((posSettled && velSettled && angleDone) || passedNoTheta)
            {
                settleTicks++;
            }
            else if (posSettled && velSettled && wp.hasTheta && std::fabs(headingError(wp.theta, pose.theta)) <= 2.8f && std::fabs(filteredAngDeriv) < 0.12f && (now - wpStartMs >= 200))
            {
                settleTicks++;
            }
            else
            {
                settleTicks = 0;
            }

            int requiredTicks = isLast ? 5 : 2;
            if (settleTicks >= requiredTicks)
            {
                if (isLast)
                {
                    break;
                }

                this->setBrakeMode(pros::E_MOTOR_BRAKE_BRAKE);
                this->tank(0, 0, true);
                int stopDelay = directionChange ? std::max(cfg.intermediateStopMs, 65) : std::max(cfg.intermediateStopMs, 0);
                if (stopDelay > 0)
                {
                    pros::delay(stopDelay);
                }
                this->setBrakeMode(pros::E_MOTOR_BRAKE_COAST);

                PoseF stoppedPose = toPoseF(this->getPose());
                prevTime = pros::millis();
                prevThrottle = 0.0f;
                handoffX = stoppedPose.x;
                handoffY = stoppedPose.y;
                idx++;
                wpInit = false;
                continue;
            }
        }

        float leftPower = signedLatOut + turnOut;
        float rightPower = signedLatOut - turnOut;
        float peak = std::max(std::fabs(leftPower), std::fabs(rightPower));
        if (peak > 127.0f)
        {
            float scale = 127.0f / peak;
            leftPower *= scale;
            rightPower *= scale;
        }

        int leftCmd = static_cast<int>(leftPower + (leftPower >= 0.0f ? 0.5f : -0.5f));
        int rightCmd = static_cast<int>(rightPower + (rightPower >= 0.0f ? 0.5f : -0.5f));
        this->tank(leftCmd, rightCmd, true);
        pros::delay(10);
    }

    this->setBrakeMode(pros::E_MOTOR_BRAKE_BRAKE);
    this->tank(0, 0, true);
    this->driftActive.store(false);
}

void DriftChassis::follow_drift_path(const std::vector<DriftWaypoint>& waypoints, int timeout)
{
    if (waypoints.empty()) return;

    this->driftActive.store(true);

    const DriftConfig cfg = this->driftConfig;
    const float blendMultiplier = std::max(cfg.lookBlendZone, 1.2f);
    const float settleRadius = std::max(cfg.settleRadius, 0.25f);
    const float closeRadius = std::max(cfg.closeRadius, settleRadius + 0.5f);

    this->setBrakeMode(pros::E_MOTOR_BRAKE_COAST);

    const uint32_t start = pros::millis();
    const uint32_t budget = static_cast<uint32_t>(std::max(timeout, 1));
    uint32_t prevTime = start;

    PoseF startPose = toPoseF(this->getPose());
    float segStartX = startPose.x;
    float segStartY = startPose.y;
    float handoffX = startPose.x;
    float handoffY = startPose.y;

    size_t idx = 0;
    float prevTravelHeading = waypoints[0].reverse ? wrapAngle180(startPose.theta + 180.0f) : startPose.theta;
    float filteredDeriv = 0.0f;
    float filteredTurn = 0.0f;
    float integral = 0.0f;
    float prevThrottle = 0.0f;
    bool firstTick = true;

    bool closeLocked = false;
    float lockedHeading = 0.0f;
    float prevStopAlong = 0.0f;
    float filteredStopDeriv = 0.0f;

    bool inFinalPID = false;
    bool finalPosSettled = false;
    bool finalHeadingLocked = false;
    float lockedFinalRobotHeading = startPose.theta;
    float prevLatError = 0.0f;
    float filteredLatDeriv = 0.0f;
    float finalLatIntegral = 0.0f;
    float prevFinalHeading = startPose.theta;
    float filteredFinalAngDeriv = 0.0f;
    float finalAngIntegral = 0.0f;
    int finalSettleTicks = 0;
    uint32_t finalPIDStartMs = 0;

    float exitSlip = 0.0f;
    float exitSlipStartX = 0.0f;
    float exitSlipStartY = 0.0f;
    float exitSlipLength = 1.0f;
    float lastCornerSlip = 0.0f;

    while (idx < waypoints.size() && !this->cancelRequested.load())
    {
        uint32_t now = pros::millis();
        if (now - start >= budget) break;

        float dtMs = static_cast<float>(now - prevTime);
        if (dtMs < 1.0f) dtMs = NOMINAL_DT_MS;
        prevTime = now;
        float dtScale = std::clamp(dtMs / NOMINAL_DT_MS, 0.5f, 3.0f);
        float dtSec = dtMs / 1000.0f;

        const DriftWaypoint& wp = waypoints[idx];
        PoseF pose = toPoseF(this->getPose());

        float dx = wp.target.x - pose.x;
        float dy = wp.target.y - pose.y;
        float dist = std::hypot(dx, dy);

        bool isLast = (idx + 1 >= waypoints.size());
        float maxSpd = static_cast<float>(std::clamp(std::abs(wp.maxSpeed), 0, 127));
        float minSpd = std::min(static_cast<float>(std::clamp(wp.minSpeed, 0, 127)), maxSpd);

        if (isLast)
        {
            float maxDecel = (wp.decelRate > 0.0) ? static_cast<float>(wp.decelRate) : (cfg.maxSlewPerTick * 1.5f);
            maxDecel = std::max(maxDecel, 0.5f);
            float maxAccel = std::max(cfg.maxSlewPerTick, 16.0f);
            float finalSettleRadius = std::min(settleRadius, 0.50f);

            float pidSwitchRadius = std::max({wp.exitRange, closeRadius, finalSettleRadius + 2.0f});
            if (!inFinalPID && dist <= pidSwitchRadius)
            {
                inFinalPID = true;
                finalPosSettled = (dist <= finalSettleRadius);
                finalHeadingLocked = false;
                lockedFinalRobotHeading = pose.theta;
                float currentTravel = wp.reverse ? wrapAngle180(pose.theta + 180.0f) : pose.theta;
                float angleToPt = compassHeading(dx, dy);
                float cosProj = std::cos(headingError(angleToPt, currentTravel) * DEG_TO_RAD);
                prevLatError = dist * cosProj;
                filteredLatDeriv = 0.0f;
                finalLatIntegral = 0.0f;
                prevFinalHeading = pose.theta;
                filteredFinalAngDeriv = 0.0f;
                finalAngIntegral = 0.0f;
                finalSettleTicks = 0;
                finalPIDStartMs = now;
            }

            if (inFinalPID)
            {
                constexpr float latKp = 11.3f;
                constexpr float latKi = 0.08f;
                constexpr float latKd = 50.0f;
                constexpr float angKp = 4.5f;
                constexpr float angKi = 0.03f;
                constexpr float angKd = 29.7f;

                float currentTravel = wp.reverse ? wrapAngle180(pose.theta + 180.0f) : pose.theta;
                float angleToPt = compassHeading(dx, dy);
                float ptHeadingErr = headingError(angleToPt, currentTravel);
                float cosProj = std::cos(ptHeadingErr * DEG_TO_RAD);
                float latError = dist * cosProj;

                float rawLatDeriv = (latError - prevLatError) / dtScale;
                prevLatError = latError;
                filteredLatDeriv = 0.40f * rawLatDeriv + 0.60f * filteredLatDeriv;

                if (std::fabs(latError) < 3.0f)
                {
                    finalLatIntegral += latError * dtSec;
                }
                else
                {
                    finalLatIntegral = 0.0f;
                }
                finalLatIntegral = std::clamp(finalLatIntegral, -20.0f, 20.0f);

                if (dist <= finalSettleRadius)
                {
                    finalPosSettled = true;
                }
                else if (dist > finalSettleRadius + 0.25f)
                {
                    finalPosSettled = false;
                }

                float signedLatOut = 0.0f;
                if (!finalPosSettled)
                {
                    float rawLatOut = (latKp * latError) + (latKi * finalLatIntegral) + (latKd * filteredLatDeriv);
                    rawLatOut = std::clamp(rawLatOut, -maxSpd, maxSpd);

                    float prevMag = std::fabs(prevThrottle);
                    float rawMag = std::fabs(rawLatOut);
                    bool sameSign = (rawLatOut * prevThrottle >= 0.0f);

                    if (sameSign)
                    {
                        if (rawMag > prevMag)
                        {
                            float allowedMag = prevMag + maxAccel * dtScale;
                            if (rawMag > allowedMag)
                            {
                                rawLatOut = (rawLatOut >= 0.0f) ? allowedMag : -allowedMag;
                            }
                        }
                        else if (dist > finalSettleRadius * 1.5f)
                        {
                            float allowedMag = std::max(0.0f, prevMag - maxDecel * dtScale);
                            if (rawMag < allowedMag)
                            {
                                rawLatOut = (rawLatOut >= 0.0f) ? allowedMag : -allowedMag;
                            }
                        }
                    }
                    else if (dist > finalSettleRadius * 1.5f && prevMag > maxDecel * dtScale)
                    {
                        float allowedMag = prevMag - maxDecel * dtScale;
                        rawLatOut = (prevThrottle >= 0.0f) ? allowedMag : -allowedMag;
                    }

                    prevThrottle = rawLatOut;

                    if (dist > std::max(finalSettleRadius, 0.85f) && std::fabs(rawLatOut) < 16.0f)
                    {
                        rawLatOut = (rawLatOut >= 0.0f) ? 16.0f : -16.0f;
                    }

                    signedLatOut = wp.reverse ? -rawLatOut : rawLatOut;
                }
                else
                {
                    prevThrottle = 0.0f;
                }

                float approachTravelH = (cosProj >= -0.15f) ? angleToPt : wrapAngle180(angleToPt + 180.0f);
                float approachRobotH = wp.reverse ? wrapAngle180(approachTravelH + 180.0f) : approachTravelH;

                float targetRobotHeading = pose.theta;
                if (wp.hasTheta)
                {
                    if (finalPosSettled || dist <= 2.5f)
                    {
                        targetRobotHeading = wp.theta;
                    }
                    else if (dist < 5.0f)
                    {
                        float blend = std::clamp((5.0f - dist) / 2.5f, 0.0f, 1.0f);
                        targetRobotHeading = wrapAngle180(approachRobotH + blend * headingError(wp.theta, approachRobotH));
                    }
                    else
                    {
                        targetRobotHeading = approachRobotH;
                    }
                }
                else if (!finalPosSettled && dist > finalSettleRadius)
                {
                    if (dist <= 3.5f)
                    {
                        if (!finalHeadingLocked)
                        {
                            finalHeadingLocked = true;
                            lockedFinalRobotHeading = (std::fabs(headingError(approachRobotH, pose.theta)) < 40.0f) ? approachRobotH : pose.theta;
                        }
                        targetRobotHeading = lockedFinalRobotHeading;
                    }
                    else
                    {
                        finalHeadingLocked = false;
                        targetRobotHeading = approachRobotH;
                    }
                }

                float angErr = headingError(targetRobotHeading, pose.theta);
                float rawAngDeriv = -wrapAngle180(pose.theta - prevFinalHeading) / dtScale;
                prevFinalHeading = pose.theta;
                filteredFinalAngDeriv = 0.35f * rawAngDeriv + 0.65f * filteredFinalAngDeriv;

                if (std::fabs(angErr) < 3.5f)
                {
                    finalAngIntegral += angErr * dtSec;
                }
                else
                {
                    finalAngIntegral = 0.0f;
                }
                finalAngIntegral = std::clamp(finalAngIntegral, -20.0f, 20.0f);

                float turnOut = 0.0f;
                if (wp.hasTheta || !finalPosSettled)
                {
                    turnOut = (angKp * angErr) + (angKi * finalAngIntegral) + (angKd * filteredFinalAngDeriv);
                    turnOut = std::clamp(turnOut, -cfg.maxTurn, cfg.maxTurn);

                    if (wp.hasTheta && finalPosSettled && std::fabs(angErr) > 1.2f && std::fabs(turnOut) < 14.0f)
                    {
                        turnOut = (angErr >= 0.0f) ? 14.0f : -14.0f;
                    }
                }

                if (!finalPosSettled && dist > 4.0f)
                {
                    float absPtAngErr = std::fabs(headingError(approachRobotH, pose.theta));
                    if (absPtAngErr >= 80.0f)
                    {
                        signedLatOut = 0.0f;
                        prevThrottle = 0.0f;
                    }
                    else if (absPtAngErr > 30.0f)
                    {
                        signedLatOut *= std::max(0.25f, std::cos(absPtAngErr * DEG_TO_RAD));
                    }
                }

                bool velSettled = std::fabs(filteredLatDeriv) < 0.06f;
                bool angleDone = !wp.hasTheta || (std::fabs(headingError(wp.theta, pose.theta)) <= 1.5f);
                if (finalPosSettled && velSettled && angleDone)
                {
                    finalSettleTicks++;
                }
                else if (finalPosSettled && velSettled && wp.hasTheta && std::fabs(headingError(wp.theta, pose.theta)) <= 2.8f && std::fabs(filteredFinalAngDeriv) < 0.12f && (now - finalPIDStartMs >= 200))
                {
                    finalSettleTicks++;
                }
                else
                {
                    finalSettleTicks = 0;
                }

                if (finalSettleTicks >= 5)
                {
                    break;
                }

                float leftPower = signedLatOut + turnOut;
                float rightPower = signedLatOut - turnOut;
                float peak = std::max(std::fabs(leftPower), std::fabs(rightPower));
                if (peak > 127.0f)
                {
                    float scale = 127.0f / peak;
                    leftPower *= scale;
                    rightPower *= scale;
                }

                int leftCmd = static_cast<int>(leftPower + (leftPower >= 0.0f ? 0.5f : -0.5f));
                int rightCmd = static_cast<int>(rightPower + (rightPower >= 0.0f ? 0.5f : -0.5f));
                this->tank(leftCmd, rightCmd, true);
                pros::delay(10);
                continue;
            }
        }

        float inX = wp.target.x - segStartX;
        float inY = wp.target.y - segStartY;
        float inLen = std::hypot(inX, inY);

        float travelX = wp.target.x - handoffX;
        float travelY = wp.target.y - handoffY;
        float travelLen = std::hypot(travelX, travelY);

        float alongSegment = dist;
        if (inLen > 0.1f)
        {
            alongSegment = (dx * inX + dy * inY) / inLen;
        }
        else if (travelLen > 0.1f)
        {
            alongSegment = (dx * travelX + dy * travelY) / travelLen;
        }

        bool directionChange = !isLast && (wp.reverse != waypoints[idx + 1].reverse);
        bool isChained = wp.chained && !isLast && !directionChange;
        float baseExitDist = std::max(wp.exitRange, 2.0f);
        float decelFloor = std::min(std::max(cfg.decelFloor, 20.0f), maxSpd);
        float alongTrack = dist;

        float baseDecelDist = std::clamp((maxSpd / 127.0f) * (32.0f / std::max(cfg.decelGain, 1.0f)), 3.5f, 10.0f);
        float segDecelCap = (travelLen > 0.5f) ? std::max(travelLen * 0.35f, settleRadius + 1.5f) : baseDecelDist;
        float effectiveDecelDist = std::min(baseDecelDist, segDecelCap);
        float effectiveCloseRadius = std::min(closeRadius, std::max(effectiveDecelDist, settleRadius + 1.2f));

        float outX = 0.0f;
        float outY = 0.0f;
        float outLen = 0.0f;
        float turnDelta = 0.0f;
        float severity = 0.0f;
        float sharpCurve = 0.0f;
        float effectiveExitDist = baseExitDist;

        if (isChained)
        {
            const DriftWaypoint& nextWp = waypoints[idx + 1];
            outX = nextWp.target.x - wp.target.x;
            outY = nextWp.target.y - wp.target.y;
            outLen = std::hypot(outX, outY);

            if (outLen > 0.01f)
            {
                float inHeading = (inLen > 0.01f) ? compassHeading(inX, inY) : compassHeading(dx, dy);
                float outHeading = compassHeading(outX, outY);
                turnDelta = headingError(outHeading, inHeading);
                float absTurn = std::fabs(turnDelta);
                severity = std::clamp(absTurn / 90.0f, 0.0f, 1.25f);
                float sharpness = std::clamp((absTurn - 20.0f) / 70.0f, 0.0f, 1.0f);
                sharpCurve = sharpness * sharpness;

                float straightScale = 0.35f + 0.65f * std::clamp(absTurn / 55.0f, 0.0f, 1.0f);
                float insideScale = straightScale * (1.0f + 0.80f * sharpCurve);
                float maxAllowedExit = (inLen > 0.1f && outLen > 0.1f) ? (std::min(inLen, outLen) * 0.50f) : (baseExitDist * 1.6f);
                effectiveExitDist = std::clamp(baseExitDist * insideScale, 2.0f, std::max(baseExitDist, maxAllowedExit));
            }

            if (dist <= effectiveExitDist || (travelLen > effectiveExitDist && alongSegment <= effectiveExitDist))
            {
                exitSlip = lastCornerSlip;
                exitSlipStartX = pose.x;
                exitSlipStartY = pose.y;
                exitSlipLength = baseExitDist * std::max(cfg.exitSlipDecayFactor, 0.1f);
                lastCornerSlip = 0.0f;

                segStartX = wp.target.x;
                segStartY = wp.target.y;
                handoffX = pose.x;
                handoffY = pose.y;
                idx++;
                integral = 0.0f;
                closeLocked = false;
                continue;
            }
        }
        else if (!isLast)
        {
            if (!closeLocked && dist < effectiveCloseRadius)
            {
                closeLocked = true;
                lockedHeading = (travelLen > 0.5f) ? compassHeading(travelX, travelY) : compassHeading(dx, dy);
                float lockedRad = lockedHeading * DEG_TO_RAD;
                prevStopAlong = dx * std::sin(lockedRad) + dy * std::cos(lockedRad);
                filteredStopDeriv = 0.0f;
            }

            if (closeLocked)
            {
                float lockedRad = lockedHeading * DEG_TO_RAD;
                alongTrack = dx * std::sin(lockedRad) + dy * std::cos(lockedRad);
                float rawStopDeriv = (alongTrack - prevStopAlong) / dtScale;
                prevStopAlong = alongTrack;
                filteredStopDeriv = 0.40f * rawStopDeriv + 0.60f * filteredStopDeriv;
            }

            bool settled = dist <= settleRadius;
            bool passed = (closeLocked && alongTrack <= 0.25f) || (travelLen > effectiveCloseRadius && alongSegment <= 0.25f);

            if (settled || passed)
            {
                this->setBrakeMode(pros::E_MOTOR_BRAKE_BRAKE);
                this->tank(0, 0, true);
                int stopDelay = directionChange ? std::max(cfg.intermediateStopMs, 65) : std::max(cfg.intermediateStopMs, 0);
                if (stopDelay > 0)
                {
                    pros::delay(stopDelay);
                }
                this->setBrakeMode(pros::E_MOTOR_BRAKE_COAST);

                PoseF stoppedPose = toPoseF(this->getPose());
                prevTime = pros::millis();
                prevThrottle = 0.0f;
                filteredDeriv = 0.0f;
                filteredTurn = 0.0f;
                exitSlip = 0.0f;
                lastCornerSlip = 0.0f;

                segStartX = wp.target.x;
                segStartY = wp.target.y;
                handoffX = stoppedPose.x;
                handoffY = stoppedPose.y;
                idx++;
                if (idx < waypoints.size())
                {
                    prevTravelHeading = waypoints[idx].reverse ? wrapAngle180(stoppedPose.theta + 180.0f) : stoppedPose.theta;
                }
                firstTick = true;
                integral = 0.0f;
                closeLocked = false;
                continue;
            }
        }

        float headingToWp = compassHeading(dx, dy);
        if (!closeLocked && travelLen > 4.0f && dist > effectiveCloseRadius)
        {
            float uSegX = travelX / travelLen;
            float uSegY = travelY / travelLen;
            float proj = std::clamp((pose.x - handoffX) * uSegX + (pose.y - handoffY) * uSegY, 0.0f, travelLen);
            float lookDist = std::clamp(proj + std::max(7.0f, dist * 0.45f), 0.0f, travelLen);
            float lineX = handoffX + uSegX * lookDist;
            float lineY = handoffY + uSegY * lookDist;
            if (std::hypot(lineX - pose.x, lineY - pose.y) > 0.5f)
            {
                headingToWp = compassHeading(lineX - pose.x, lineY - pose.y);
            }
        }

        float targetHeading = headingToWp;
        float throttle = maxSpd;
        bool inCorner = false;

        if (!isChained)
        {
            if (closeLocked)
            {
                targetHeading = lockedHeading;
            }

            if (isLast)
            {
                float maxDecel = (wp.decelRate > 0.0) ? static_cast<float>(wp.decelRate) : (cfg.maxSlewPerTick * 1.5f);
                maxDecel = std::max(maxDecel, 0.5f);
                float refSpeed = std::max(prevThrottle, maxSpd * 0.65f);
                float ticksNeeded = std::max(0.0f, refSpeed - decelFloor) / maxDecel;
                float decelRampDist = settleRadius + ticksNeeded * 0.22f * (maxSpd / 127.0f);
                if (dist <= decelRampDist)
                {
                    float ratio = std::clamp((dist - settleRadius) / std::max(decelRampDist - settleRadius, 0.5f), 0.0f, 1.0f);
                    throttle = std::clamp(decelFloor + (maxSpd - decelFloor) * ratio, decelFloor, maxSpd);
                }
                else
                {
                    throttle = maxSpd;
                }
            }
            else
            {
                float remDist = closeLocked ? std::max(alongTrack, 0.0f) : dist;
                if (closeLocked)
                {
                    constexpr float stopKp = 11.3f;
                    constexpr float stopKd = 45.0f;
                    float pidSpd = (stopKp * remDist) + (stopKd * filteredStopDeriv);
                    throttle = std::clamp(pidSpd, 16.0f, maxSpd);
                }
                else if (remDist < effectiveDecelDist)
                {
                    float ratio = std::clamp(remDist / std::max(effectiveDecelDist, 0.5f), 0.0f, 1.0f);
                    float decelSpeed = decelFloor + (maxSpd - decelFloor) * std::sqrt(ratio);
                    throttle = std::clamp(decelSpeed, decelFloor, maxSpd);
                }
                else
                {
                    throttle = maxSpd;
                }
            }
        }
        else if (outLen > 0.01f)
        {
            float segCap = (inLen > effectiveExitDist + 2.0f) ? std::max(inLen * 0.82f, effectiveExitDist + 2.0f) : (effectiveExitDist * 1.6f);
            float dynamicBlendMult = 1.15f + (blendMultiplier - 1.15f) * sharpCurve;
            float blendZone = std::min(effectiveExitDist * dynamicBlendMult, segCap);
            float cornerDist = std::min(dist, std::max(alongSegment, 0.0f));

            if (cornerDist < blendZone)
            {
                inCorner = true;

                float progress = std::clamp((cornerDist - effectiveExitDist) / std::max(blendZone - effectiveExitDist, 0.5f), 0.0f, 1.0f);
                float t = 1.0f - progress;
                float blendRatio = t * t * (3.0f - 2.0f * t);

                float outHeading = compassHeading(outX, outY);
                float currentTravel = wp.reverse ? wrapAngle180(pose.theta + 180.0f) : pose.theta;
                float turnRemaining = std::fabs(headingError(outHeading, currentTravel));
                float remainingRatio = std::clamp(turnRemaining / std::max(std::fabs(turnDelta), 15.0f), 0.0f, 1.0f);

                float slipMag = std::min(cfg.cornerSlipCap, std::fabs(turnDelta) * cfg.cornerSlipGain) * sharpCurve;
                float slipLead = (turnDelta >= 0.0f ? 1.0f : -1.0f) * slipMag * blendRatio * remainingRatio;
                lastCornerSlip = slipLead;

                float uInX = (inLen > 0.01f) ? (inX / inLen) : (dx / std::max(dist, 0.01f));
                float uInY = (inLen > 0.01f) ? (inY / inLen) : (dy / std::max(dist, 0.01f));
                float uOutX = outX / outLen;
                float uOutY = outY / outLen;

                float inwardCut = effectiveExitDist * 0.55f * sharpCurve * blendRatio;
                float leadScale = 0.25f + 0.75f * sharpCurve;
                float maxLead = std::min(outLen * 0.70f, effectiveExitDist * (0.9f + cfg.carrotLeadFraction)) * leadScale;
                float leadDist = std::max(maxLead * blendRatio, std::min(outLen * 0.45f, 4.0f) * blendRatio);

                float carrotX = wp.target.x - uInX * inwardCut + uOutX * leadDist;
                float carrotY = wp.target.y - uInY * inwardCut + uOutY * leadDist;

                float cdx = carrotX - pose.x;
                float cdy = carrotY - pose.y;
                float cDist = std::hypot(cdx, cdy);

                if (cDist < 3.5f)
                {
                    exitSlip = 0.0f;
                    lastCornerSlip = 0.0f;
                    segStartX = wp.target.x;
                    segStartY = wp.target.y;
                    handoffX = pose.x;
                    handoffY = pose.y;
                    idx++;
                    integral = 0.0f;
                    closeLocked = false;
                    continue;
                }

                float carrotHeading = compassHeading(cdx, cdy);
                float blendedBase = headingToWp + blendRatio * headingError(carrotHeading, headingToWp);
                targetHeading = wrapAngle180(blendedBase + slipLead);

                float cornerSpeedScale = 1.0f - (cfg.cornerSpeedPenalty * sharpCurve * blendRatio);
                throttle = std::max(maxSpd * cornerSpeedScale, minSpd);
            }
        }

        exitSlip = 0.0f;

        float currentTravelHeading = wp.reverse ? wrapAngle180(pose.theta + 180.0f) : pose.theta;
        float hError = headingError(targetHeading, currentTravelHeading);
        float absHError = std::fabs(hError);

        if (inCorner)
        {
            float cosAlign = std::cos(hError * DEG_TO_RAD);
            float minCornerAlign = (absHError > 85.0f) ? 0.20f : 0.55f;
            float alignment = std::max(cosAlign, minCornerAlign);
            throttle = std::max(throttle * alignment, minSpd);
        }
        else if (absHError >= 80.0f)
        {
            throttle = 0.0f;
        }
        else if (absHError > 25.0f)
        {
            float normErr = (absHError - 25.0f) / 55.0f;
            float alignment = std::clamp(1.0f - 0.80f * normErr * normErr, 0.20f, 1.0f);
            throttle *= alignment;
        }

        if (isLast)
        {
            float upSlew = (travelLen > 0.1f && travelLen < 24.0f) ? std::max(cfg.maxSlewPerTick, 18.0f) : cfg.maxSlewPerTick;
            float downDecel = (wp.decelRate > 0.0) ? static_cast<float>(wp.decelRate) : (cfg.maxSlewPerTick * 1.5f);
            if (upSlew > 0.0f && throttle > prevThrottle)
            {
                throttle = std::min(throttle, prevThrottle + upSlew * dtScale);
            }
            if (downDecel > 0.0f && throttle < prevThrottle && absHError < 80.0f)
            {
                throttle = std::max(throttle, prevThrottle - downDecel * dtScale);
            }
        }
        else
        {
            float activeSlew = (wp.slew >= 0.0) ? static_cast<float>(wp.slew) : cfg.maxSlewPerTick;
            if (activeSlew > 0.0f)
            {
                float effectiveUpSlew = (travelLen > 0.1f && travelLen < 24.0f) ? std::max(activeSlew, 18.0f) : activeSlew;
                if (throttle > prevThrottle)
                {
                    throttle = std::min(throttle, prevThrottle + effectiveUpSlew * dtScale);
                }
                else if (throttle < prevThrottle && absHError < 80.0f && !closeLocked)
                {
                    float downRate = isChained ? (activeSlew * 0.70f * dtScale) : (activeSlew * 1.60f * dtScale);
                    throttle = std::max(throttle, prevThrottle - downRate);
                }
            }
        }
        prevThrottle = throttle;

        if (absHError < cfg.integralWindup)
        {
            integral += hError * dtSec;
        }
        else
        {
            integral = 0.0f;
        }
        integral = std::clamp(integral, -cfg.integralCap, cfg.integralCap);

        float rawMeasDeriv = firstTick ? 0.0f : (-wrapAngle180(currentTravelHeading - prevTravelHeading) / dtScale);
        firstTick = false;
        prevTravelHeading = currentTravelHeading;
        filteredDeriv = 0.35f * rawMeasDeriv + 0.65f * filteredDeriv;

        float rawTurn = (hError * cfg.headingKp)
                      + (integral * cfg.headingKi)
                      + (filteredDeriv * cfg.headingKd);
        rawTurn = std::clamp(rawTurn, -cfg.maxTurn, cfg.maxTurn);
        filteredTurn = 0.55f * rawTurn + 0.45f * filteredTurn;

        if (!inCorner && absHError >= 80.0f && std::fabs(filteredTurn) < 18.0f)
        {
            filteredTurn = (hError >= 0.0f) ? 18.0f : -18.0f;
        }

        float overflow = std::max(0.0f, (throttle + std::fabs(filteredTurn)) - 127.0f);
        float turnPriority = (absHError > 25.0f) ? 0.80f : 0.25f;
        float effectiveThrottle = std::max(0.0f, throttle - turnPriority * overflow);
        float signedThrottle = wp.reverse ? -effectiveThrottle : effectiveThrottle;

        float leftPower = signedThrottle + filteredTurn;
        float rightPower = signedThrottle - filteredTurn;

        float peak = std::max(std::fabs(leftPower), std::fabs(rightPower));
        if (peak > 127.0f)
        {
            float scale = 127.0f / peak;
            leftPower *= scale;
            rightPower *= scale;
        }

        int leftCmd = static_cast<int>(leftPower + (leftPower >= 0.0f ? 0.5f : -0.5f));
        int rightCmd = static_cast<int>(rightPower + (rightPower >= 0.0f ? 0.5f : -0.5f));
        this->tank(leftCmd, rightCmd, true);
        pros::delay(10);
    }

    this->setBrakeMode(pros::E_MOTOR_BRAKE_BRAKE);
    this->tank(0, 0, true);
    this->driftActive.store(false);
}

std::vector<RamsetePoint> DriftChassis::load_path(const std::string& filename) const
{
    std::vector<RamsetePoint> points;
    if (filename.empty()) return points;

    FILE* fp = std::fopen(filename.c_str(), "r");
    if (fp == nullptr && filename[0] != '/')
    {
        std::string usdPath = "/usd/" + filename;
        fp = std::fopen(usdPath.c_str(), "r");
    }
    if (fp == nullptr) return points;

    struct BezierSeg {
        float x0, y0, cx0, cy0, cx1, cy1, x1, y1, maxVel;
        bool rev;
    };
    std::vector<BezierSeg> bezierSegs;

    float profMaxVel = this->driftConfig.ramseteMaxVelInPerSec;
    float profMaxAccel = this->driftConfig.ramseteMaxAccel;
    float profMaxDecel = this->driftConfig.ramseteMaxDecel;
    float profMinSpeed127 = 15.0f;
    float profMinBent = 0.05f;
    float profMaxBent = 0.65f;
    float profLatAccel = this->driftConfig.ramseteMaxLatAccel;

    char line[256];
    bool needAccel = false;
    while (std::fgets(line, sizeof(line), fp) != nullptr)
    {
        char* p = line;
        while (*p != '\0' && std::isspace(static_cast<unsigned char>(*p)))
        {
            p++;
        }
        if (*p == '\0' || *p == '#') continue;

        for (char* c = p; *c != '\0'; ++c)
        {
            if (*c == ',' || *c == ';' || *c == '\t')
            {
                *c = ' ';
            }
        }

        if (std::isalpha(static_cast<unsigned char>(*p)))
        {
            char tag[32] = {0};
            float x0 = 0.0f, y0 = 0.0f, cx0 = 0.0f, cy0 = 0.0f, cx1 = 0.0f, cy1 = 0.0f, x1 = 0.0f, y1 = 0.0f;
            float maxVel = 127.0f;
            int revFlag = 0;
            int bParsed = std::sscanf(p, "%31s %f %f %f %f %f %f %f %f %f %d",
                                      tag, &x0, &y0, &cx0, &cy0, &cx1, &cy1, &x1, &y1, &maxVel, &revFlag);
            if (bParsed >= 9 && (tag[0] == 'B' || tag[0] == 'b'))
            {
                bezierSegs.push_back({x0, y0, cx0, cy0, cx1, cy1, x1, y1, std::clamp(std::fabs(maxVel), 5.0f, 127.0f), revFlag != 0});
            }
            else if (tag[0] == 'P' || tag[0] == 'p')
            {
                float pv[7] = {profMaxVel, profMaxAccel, profMaxDecel, profMinSpeed127, profMinBent, profMaxBent, profLatAccel};
                int pParsed = std::sscanf(p, "%31s %f %f %f %f %f %f %f", tag, &pv[0], &pv[1], &pv[2], &pv[3], &pv[4], &pv[5], &pv[6]);
                if (pParsed >= 2) profMaxVel = std::clamp(pv[0], 10.0f, 120.0f);
                if (pParsed >= 3) profMaxAccel = std::clamp(pv[1], 5.0f, 400.0f);
                if (pParsed >= 4) profMaxDecel = std::clamp(pv[2], 5.0f, 400.0f);
                if (pParsed >= 5) profMinSpeed127 = std::clamp(pv[3], 0.0f, 127.0f);
                if (pParsed >= 6) profMinBent = std::max(pv[4], 0.0f);
                if (pParsed >= 7) profMaxBent = std::max(pv[5], profMinBent + 0.01f);
                if (pParsed >= 8) profLatAccel = std::clamp(pv[6], 5.0f, 400.0f);
            }
            continue;
        }

        float t = 0.0f;
        float x = 0.0f;
        float y = 0.0f;
        float theta = 0.0f;
        float v = 0.0f;
        float omega = 0.0f;
        float accel = 0.0f;

        int parsed = std::sscanf(p, "%f %f %f %f %f %f %f", &t, &x, &y, &theta, &v, &omega, &accel);
        if (parsed >= 6)
        {
            if (parsed == 6)
            {
                needAccel = true;
            }
            points.emplace_back(t, x, y, theta, v, omega, accel);
        }
    }
    std::fclose(fp);

    if (!bezierSegs.empty())
    {
        points.clear();
        constexpr int SUBDIV = 120;
        const float MAX_ACCEL = profMaxAccel;
        const float MAX_DECEL = profMaxDecel;
        const float MAX_LAT_ACCEL = profLatAccel;
        const float minSpeedIn = (profMinSpeed127 / 127.0f) * profMaxVel;
        const float bentSpan = std::max(0.01f, profMaxBent - profMinBent);

        struct RawSample {
            float x, y, theta, curvature, arcS, vLimit;
            bool rev;
        };
        std::vector<RawSample> allSamples;
        allSamples.reserve(bezierSegs.size() * SUBDIV + 1);
        float totalS = 0.0f;

        for (size_t sIdx = 0; sIdx < bezierSegs.size(); ++sIdx)
        {
            const auto& seg = bezierSegs[sIdx];
            float prevX = seg.x0;
            float prevY = seg.y0;

            for (int i = 0; i <= SUBDIV; ++i)
            {
                if (sIdx > 0 && i == 0) continue;
                float u = static_cast<float>(i) / static_cast<float>(SUBDIV);
                float mu = 1.0f - u;
                float mu2 = mu * mu;
                float u2 = u * u;

                float x = (mu2 * mu) * seg.x0 + 3.0f * (mu2 * u) * seg.cx0 + 3.0f * (mu * u2) * seg.cx1 + (u2 * u) * seg.x1;
                float y = (mu2 * mu) * seg.y0 + 3.0f * (mu2 * u) * seg.cy0 + 3.0f * (mu * u2) * seg.cy1 + (u2 * u) * seg.y1;

                float dx = 3.0f * mu2 * (seg.cx0 - seg.x0) + 6.0f * mu * u * (seg.cx1 - seg.cx0) + 3.0f * u2 * (seg.x1 - seg.cx1);
                float dy = 3.0f * mu2 * (seg.cy0 - seg.y0) + 6.0f * mu * u * (seg.cy1 - seg.cy0) + 3.0f * u2 * (seg.y1 - seg.cy1);
                float ddx = 6.0f * mu * (seg.cx1 - 2.0f * seg.cx0 + seg.x0) + 6.0f * u * (seg.x1 - 2.0f * seg.cx1 + seg.cx0);
                float ddy = 6.0f * mu * (seg.cy1 - 2.0f * seg.cy0 + seg.y0) + 6.0f * u * (seg.y1 - 2.0f * seg.cy1 + seg.cy0);

                if (!allSamples.empty())
                {
                    totalS += std::hypot(x - prevX, y - prevY);
                }
                prevX = x;
                prevY = y;

                float speedSq = dx * dx + dy * dy;
                float speedNorm = std::sqrt(speedSq);
                float theta = (speedNorm > 1e-4f) ? compassHeading(dx, dy) : (!allSamples.empty() ? allSamples.back().theta : 0.0f);
                if (seg.rev)
                {
                    theta = wrapAngle180(theta + 180.0f);
                }
                float curv = (speedNorm > 1e-4f) ? ((dy * ddx - dx * ddy) / (speedSq * speedNorm)) : 0.0f;
                float absCurv = std::fabs(curv);
                float segMaxIn = (std::max(profMinSpeed127, seg.maxVel) / 127.0f) * profMaxVel;
                float bentFactor = (absCurv > profMinBent) ? std::min(1.0f, (absCurv - profMinBent) / bentSpan) : 0.0f;
                float vLim = segMaxIn - bentFactor * std::max(0.0f, segMaxIn - minSpeedIn);
                if (absCurv > 1e-4f)
                {
                    vLim = std::min(vLim, std::sqrt(MAX_LAT_ACCEL / absCurv));
                }
                vLim = std::max(std::min(minSpeedIn, segMaxIn), vLim);
                allSamples.push_back({x, y, theta, curv, totalS, vLim, seg.rev});
            }
        }

        const size_t N = allSamples.size();
        if (N >= 2)
        {
            std::vector<float> vel(N, 0.0f);
            vel[0] = std::min(allSamples[0].vLimit, std::max(8.0f, minSpeedIn));
            for (size_t i = 1; i < N; ++i)
            {
                float ds = allSamples[i].arcS - allSamples[i - 1].arcS;
                float vNext = std::sqrt(vel[i - 1] * vel[i - 1] + 2.0f * MAX_ACCEL * std::max(ds, 0.0f));
                vel[i] = std::min(vNext, allSamples[i].vLimit);
                if (allSamples[i].rev != allSamples[i - 1].rev)
                {
                    vel[i] = 0.0f;
                }
            }
            vel[N - 1] = 0.0f;
            for (size_t i = N - 1; i-- > 0;)
            {
                float ds = allSamples[i + 1].arcS - allSamples[i].arcS;
                float vPrev = std::sqrt(vel[i + 1] * vel[i + 1] + 2.0f * MAX_DECEL * std::max(ds, 0.0f));
                vel[i] = std::min(vel[i], vPrev);
            }

            float curT = 0.0f;
            for (size_t i = 0; i < N; ++i)
            {
                if (i > 0)
                {
                    float ds = allSamples[i].arcS - allSamples[i - 1].arcS;
                    float avgV = std::max((vel[i] + vel[i - 1]) * 0.5f, 2.0f);
                    curT += ds / avgV;
                }
                float signedV = allSamples[i].rev ? -vel[i] : vel[i];
                float omegaDeg = (vel[i] * allSamples[i].curvature) * RAD_TO_DEG;
                points.emplace_back(curT, allSamples[i].x, allSamples[i].y, allSamples[i].theta, signedV, omegaDeg, 0.0f);
            }
        }
        needAccel = true;
    }

    if (needAccel && points.size() >= 2)
    {
        for (size_t i = 0; i < points.size(); ++i)
        {
            if (i + 1 < points.size())
            {
                float dt = points[i + 1].t - points[i].t;
                points[i].accel = (dt > 0.0001f) ? ((points[i + 1].v - points[i].v) / dt) : 0.0f;
            }
            else
            {
                points[i].accel = 0.0f;
            }
        }
    }

    return points;
}

void DriftChassis::follow_path(const std::vector<RamsetePoint>& points, int timeout, bool reverse)
{
    this->execute_single_chain_path(points, timeout, reverse, -1, true);
}

void DriftChassis::execute_single_chain_path(const std::vector<RamsetePoint>& points, int timeout, bool reverse, int chainIndex, bool isLastPath)
{
    if (points.empty()) return;

    this->driftActive.store(true);

    const DriftConfig cfg = this->driftConfig;
    constexpr float IN_TO_M = 0.0254f;
    constexpr float M_TO_IN = 1.0f / IN_TO_M;

    const float ramseteB = std::max(cfg.ramseteB, 0.1f);
    const float ramseteZeta = std::max(cfg.ramseteZeta, 0.1f);
    const float maxVelIn = std::max(cfg.ramseteMaxVelInPerSec, 10.0f);
    const float kV = (cfg.ramseteKv > 0.001f) ? cfg.ramseteKv : ((127.0f - cfg.ramseteKs) / maxVelIn);
    const float effectiveTrack = std::max(cfg.ramseteTrackWidth, 1.0f) * std::max(cfg.ramseteScrubFactor, 0.5f);
    const float halfTrack = effectiveTrack * 0.5f;
    const float maxOmega = maxVelIn / std::max(halfTrack, 1.0f);

    this->setBrakeMode(pros::E_MOTOR_BRAKE_COAST);

    const float initTheta = reverse ? wrapAngle180(points.front().theta + 180.0f) : points.front().theta;
    const uint32_t budget = static_cast<uint32_t>(std::max(timeout, 1));
    const uint32_t alignStart = pros::millis();

    if (chainIndex <= 0)
    {
        PoseF p0 = toPoseF(this->getPose());
        if (std::hypot(p0.x - points.front().x, p0.y - points.front().y) > 3.0f)
        {
            this->setPose(points.front().x, points.front().y, initTheta);
        }
    }

    {
        PoseF p1 = toPoseF(this->getPose());
        float hErr0 = headingError(initTheta, p1.theta);
        float alignThreshold = (chainIndex > 0) ? 12.0f : 4.0f;
        if (std::fabs(hErr0) > alignThreshold)
        {
            float prevH = p1.theta;
            int settleCount = 0;
            while (!this->cancelRequested.load() && (pros::millis() - alignStart) < std::min<uint32_t>(1200, budget))
            {
                PoseF cur = toPoseF(this->getPose());
                float hErr = headingError(initTheta, cur.theta);
                if (std::fabs(hErr) <= 2.5f)
                {
                    if (++settleCount >= 3) break;
                }
                else
                {
                    settleCount = 0;
                }
                float angDeriv = -wrapAngle180(cur.theta - prevH);
                prevH = cur.theta;
                float turnCmd = std::clamp(2.1f * hErr + 14.0f * angDeriv, -90.0f, 90.0f);
                if (std::fabs(hErr) > 2.5f && std::fabs(turnCmd) < 16.0f)
                {
                    turnCmd = (turnCmd >= 0.0f) ? 16.0f : -16.0f;
                }
                int turnInt = static_cast<int>(turnCmd + (turnCmd >= 0.0f ? 0.5f : -0.5f));
                this->tank(turnInt, -turnInt, true);
                pros::delay(10);
            }
            this->tank(0, 0, true);
        }
    }

    std::vector<float> distAlongPath(points.size(), 0.0f);
    for (size_t k = 1; k < points.size(); ++k)
    {
        distAlongPath[k] = distAlongPath[k - 1] + std::hypot(points[k].x - points[k - 1].x, points[k].y - points[k - 1].y);
    }

    const uint32_t start = pros::millis();
    const uint32_t usedAlignMs = start - alignStart;
    const uint32_t remainingBudget = (budget > usedAlignMs) ? (budget - usedAlignMs) : 1;
    const float startT = points.front().t;
    const float endT = points.back().t;
    const float totalDuration = std::max(endT - startT, 0.0f);

    size_t segIdx = 0;
    size_t closestIdx = 0;
    size_t lastReportedIdx = 0;
    float prevLeftPower = 0.0f;
    float prevRightPower = 0.0f;
    float prevWCmdRad = 0.0f;
    bool hasPrevW = false;
    float trajT = startT;
    uint32_t prevLoopMs = start;

    while (!this->cancelRequested.load())
    {
        uint32_t now = pros::millis();
        uint32_t elapsedMs = now - start;
        if (elapsedMs >= remainingBudget) break;
        float loopDt = std::clamp(static_cast<float>(now - prevLoopMs) / 1000.0f, 0.0f, 0.05f);
        prevLoopMs = now;

        PoseF curPose = toPoseF(this->getPose());
        size_t searchEnd = std::min(points.size() - 1, closestIdx + 40);
        float bestDistSq = 1e9f;
        size_t bestIdx = closestIdx;
        for (size_t k = closestIdx; k <= searchEnd; ++k)
        {
            float ddx = points[k].x - curPose.x;
            float ddy = points[k].y - curPose.y;
            float d2 = ddx * ddx + ddy * ddy;
            if (d2 < bestDistSq)
            {
                bestDistSq = d2;
                bestIdx = k;
            }
        }
        closestIdx = bestIdx;

        if (chainIndex >= 0)
        {
            if (closestIdx != lastReportedIdx)
            {
                lastReportedIdx = closestIdx;
                if (this->onWaypointHitCb)
                {
                    this->onWaypointHitCb(chainIndex, closestIdx, points[closestIdx]);
                }
            }
            float traveledDist = distAlongPath[closestIdx];
            for (auto& act : this->pathActions)
            {
                if (act.pathIndex == chainIndex && !act.executed)
                {
                    if (act.byPointIndex && closestIdx >= act.pointIndex)
                    {
                        act.executed = true;
                        act.action();
                    }
                    else if (!act.byPointIndex && traveledDist >= act.triggerDistance)
                    {
                        act.executed = true;
                        act.action();
                    }
                }
            }
        }

        trajT = std::min(trajT + loopDt, endT);
        float elapsedSec = static_cast<float>(elapsedMs) / 1000.0f;
        if (trajT >= endT - 1e-4f && (closestIdx + 4 >= points.size() || std::hypot(points.back().x - curPose.x, points.back().y - curPose.y) <= 2.0f)) break;
        if (elapsedSec > totalDuration + 2.5f) break;

        float queryT = trajT;
        while (segIdx + 1 < points.size() && points[segIdx + 1].t < queryT)
        {
            segIdx++;
        }

        RamsetePoint targetPt = points.back();
        if (segIdx + 1 < points.size())
        {
            const RamsetePoint& p0 = points[segIdx];
            const RamsetePoint& p1 = points[segIdx + 1];
            float span = p1.t - p0.t;
            float alpha = (span > 0.0001f) ? std::clamp((queryT - p0.t) / span, 0.0f, 1.0f) : 0.0f;
            float dTheta = headingError(p1.theta, p0.theta);

            targetPt.t = queryT;
            targetPt.x = p0.x + alpha * (p1.x - p0.x);
            targetPt.y = p0.y + alpha * (p1.y - p0.y);
            targetPt.theta = wrapAngle180(p0.theta + alpha * dTheta);
            targetPt.v = p0.v + alpha * (p1.v - p0.v);
            targetPt.omega = p0.omega + alpha * (p1.omega - p0.omega);
            targetPt.accel = p0.accel + alpha * (p1.accel - p0.accel);
        }

        if (reverse)
        {
            targetPt.v = -targetPt.v;
            targetPt.accel = -targetPt.accel;
            targetPt.theta = wrapAngle180(targetPt.theta + 180.0f);
        }

        PoseF pose = toPoseF(this->getPose());
        float poseThetaRad = pose.theta * DEG_TO_RAD;
        float sinH = std::sin(poseThetaRad);
        float cosH = std::cos(poseThetaRad);

        float dx = targetPt.x - pose.x;
        float dy = targetPt.y - pose.y;

        float exM = (dx * sinH + dy * cosH) * IN_TO_M;
        float eyM = (-dx * cosH + dy * sinH) * IN_TO_M;
        float eThetaRad = headingError(targetPt.theta, pose.theta) * DEG_TO_RAD;

        float vdM = targetPt.v * IN_TO_M;
        float wdRad = targetPt.omega * DEG_TO_RAD;

        float k = std::max(1.4f, 2.0f * ramseteZeta * std::sqrt(wdRad * wdRad + ramseteB * vdM * vdM));
        float sincE = (std::fabs(eThetaRad) < 1e-4f) ? (1.0f - (eThetaRad * eThetaRad) / 6.0f) : (std::sin(eThetaRad) / eThetaRad);

        float eyWeight = (std::fabs(eThetaRad) > 0.785f) ? 0.0f : 1.0f;
        float vM = vdM * std::cos(eThetaRad) + k * exM;
        float wRawRad = wdRad + k * eThetaRad - eyWeight * ramseteB * vdM * sincE * eyM;

        float slipScale = 1.0f + cfg.ramseteSlipGain * std::fabs(vdM);
        float wCmdRad = std::clamp(wRawRad * slipScale, -maxOmega, maxOmega);

        float alphaRad = 0.0f;
        if (hasPrevW && loopDt > 0.0005f)
        {
            alphaRad = std::clamp((wCmdRad - prevWCmdRad) / loopDt, -40.0f, 40.0f);
        }
        prevWCmdRad = wCmdRad;
        hasPrevW = true;

        float vIn = vM * M_TO_IN;
        float diffIn = wCmdRad * halfTrack;

        float vLeft = vIn + diffIn;
        float vRight = vIn - diffIn;

        float diffAccel = alphaRad * halfTrack;
        float accelLeft = targetPt.accel + diffAccel;
        float accelRight = targetPt.accel - diffAccel;

        auto speedToPower = [kV, &cfg](float spd, float accel) -> float
        {
            if (std::fabs(spd) < 0.05f && std::fabs(accel) < 0.5f) return 0.0f;
            float sign = (spd >= 0.0f) ? 1.0f : -1.0f;
            if (std::fabs(spd) < 0.05f) sign = (accel >= 0.0f) ? 1.0f : -1.0f;
            return (kV * spd) + (sign * cfg.ramseteKs) + (cfg.ramseteKa * accel);
        };

        float leftPower = speedToPower(vLeft, accelLeft);
        float rightPower = speedToPower(vRight, accelRight);

        float peak = std::max(std::fabs(leftPower), std::fabs(rightPower));
        if (peak > 127.0f)
        {
            float scale = 127.0f / peak;
            leftPower *= scale;
            rightPower *= scale;
        }

        const float maxSlew = std::max(cfg.maxSlewPerTick * 2.5f, 18.0f);
        leftPower = std::clamp(leftPower, prevLeftPower - maxSlew, prevLeftPower + maxSlew);
        rightPower = std::clamp(rightPower, prevRightPower - maxSlew, prevRightPower + maxSlew);
        prevLeftPower = leftPower;
        prevRightPower = rightPower;

        int leftCmd = static_cast<int>(leftPower + (leftPower >= 0.0f ? 0.5f : -0.5f));
        int rightCmd = static_cast<int>(rightPower + (rightPower >= 0.0f ? 0.5f : -0.5f));
        this->tank(leftCmd, rightCmd, true);
        pros::delay(10);
    }

    if (!this->cancelRequested.load())
    {
        RamsetePoint endPt = points.back();
        if (reverse)
        {
            endPt.theta = wrapAngle180(endPt.theta + 180.0f);
        }

        bool needFullSettle = (isLastPath || this->stopAtNextPathRequested.load());
        uint32_t settleTimeoutMs = needFullSettle ? 900 : 0;
        if (!needFullSettle)
        {
            PoseF curP = toPoseF(this->getPose());
            float dEnd = std::hypot(endPt.x - curP.x, endPt.y - curP.y);
            if (dEnd > 2.5f)
            {
                settleTimeoutMs = 120;
            }
        }
        float settleDist = needFullSettle ? 0.45f : 0.85f;
        float settleHeading = needFullSettle ? 1.5f : 3.0f;

        uint32_t settleStart = pros::millis();
        uint32_t prevTime = settleStart;
        float prevLatErr = 0.0f;
        float filteredLatDeriv = 0.0f;
        float prevHeading = static_cast<float>(this->getPose().theta);
        float filteredAngDeriv = 0.0f;
        int settleTicks = 0;
        bool firstSettle = true;

        while (!this->cancelRequested.load() && settleTimeoutMs > 0)
        {
            uint32_t now = pros::millis();
            if ((now - start >= budget) || (now - settleStart >= settleTimeoutMs)) break;

            float dtMs = static_cast<float>(now - prevTime);
            if (dtMs < 1.0f) dtMs = NOMINAL_DT_MS;
            prevTime = now;
            float dtScale = std::clamp(dtMs / NOMINAL_DT_MS, 0.5f, 3.0f);

            PoseF pose = toPoseF(this->getPose());
            float dx = endPt.x - pose.x;
            float dy = endPt.y - pose.y;
            float dist = std::hypot(dx, dy);
            float hErr = headingError(endPt.theta, pose.theta);
            float steerErr = hErr;
            if (dist > 1.0f)
            {
                float angleToPt = compassHeading(dx, dy);
                float fwdErr = headingError(angleToPt, pose.theta);
                float toPtH = (std::fabs(fwdErr) > 90.0f) ? wrapAngle180(angleToPt + 180.0f) : angleToPt;
                float blend = std::clamp((dist - 1.0f) / 2.0f, 0.0f, 1.0f);
                steerErr = headingError(wrapAngle180(endPt.theta + blend * headingError(toPtH, endPt.theta)), pose.theta);
            }

            float poseRad = pose.theta * DEG_TO_RAD;
            float latErr = dx * std::sin(poseRad) + dy * std::cos(poseRad);
            float rawLatDeriv = firstSettle ? 0.0f : ((latErr - prevLatErr) / dtScale);
            prevLatErr = latErr;
            filteredLatDeriv = 0.40f * rawLatDeriv + 0.60f * filteredLatDeriv;

            float rawAngDeriv = firstSettle ? 0.0f : (-wrapAngle180(pose.theta - prevHeading) / dtScale);
            prevHeading = pose.theta;
            filteredAngDeriv = 0.35f * rawAngDeriv + 0.65f * filteredAngDeriv;
            firstSettle = false;

            if (dist <= settleDist && std::fabs(hErr) <= settleHeading && std::fabs(filteredLatDeriv) < 0.08f)
            {
                settleTicks++;
            }
            else
            {
                settleTicks = 0;
            }
            if (settleTicks >= 3) break;

            float latOut = (dist > 0.3f) ? std::clamp(11.3f * latErr + 50.0f * filteredLatDeriv, -55.0f, 55.0f) : 0.0f;
            float turnOut = std::clamp(4.5f * steerErr + 29.7f * filteredAngDeriv, -cfg.maxTurn, cfg.maxTurn);

            float leftPower = latOut + turnOut;
            float rightPower = latOut - turnOut;
            float peak = std::max(std::fabs(leftPower), std::fabs(rightPower));
            if (peak > 127.0f)
            {
                float scale = 127.0f / peak;
                leftPower *= scale;
                rightPower *= scale;
            }

            int leftCmd = static_cast<int>(leftPower + (leftPower >= 0.0f ? 0.5f : -0.5f));
            int rightCmd = static_cast<int>(rightPower + (rightPower >= 0.0f ? 0.5f : -0.5f));
            this->tank(leftCmd, rightCmd, true);
            pros::delay(10);
        }
    }

    if (chainIndex >= 0)
    {
        for (auto& act : this->pathActions)
        {
            if (act.pathIndex == chainIndex && !act.executed)
            {
                act.executed = true;
                act.action();
            }
        }
    }

    if (isLastPath)
    {
        this->setBrakeMode(pros::E_MOTOR_BRAKE_BRAKE);
        this->tank(0, 0, true);
        this->driftActive.store(false);
    }
}

void DriftChassis::run_drive_forward(float distance, int velocity, bool reverse, double slew, int timeout)
{
    float targetDist = std::fabs(distance);
    if (targetDist < 0.05f)
    {
        this->driftActive.store(false);
        return;
    }

    bool goReverse = (distance < 0.0f) ? !reverse : reverse;
    float maxSpd = static_cast<float>(std::clamp(std::abs(velocity), 0, 127));
    if (maxSpd <= 0.0f)
    {
        this->driftActive.store(false);
        return;
    }

    const DriftConfig cfg = this->driftConfig;
    float activeSlew = (slew > 0.0) ? static_cast<float>(slew) : cfg.maxSlewPerTick;

    constexpr float latKp = 11.3f;
    constexpr float latKi = 0.08f;
    constexpr float latKd = 50.0f;
    constexpr float angKp = 4.5f;
    constexpr float angKi = 0.03f;
    constexpr float angKd = 29.7f;
    constexpr float settleTol = 0.40f;

    this->setBrakeMode(pros::E_MOTOR_BRAKE_COAST);

    const uint32_t start = pros::millis();
    const uint32_t budget = static_cast<uint32_t>(std::max(timeout, 1));
    uint32_t prevTime = start;

    PoseF startPose = toPoseF(this->getPose());
    float targetHeading = startPose.theta;
    float headingRad = targetHeading * DEG_TO_RAD;
    float dirX = std::sin(headingRad);
    float dirY = std::cos(headingRad);

    float prevError = targetDist;
    float filteredLatDeriv = 0.0f;
    float latIntegral = 0.0f;
    float prevHeading = startPose.theta;
    float filteredAngDeriv = 0.0f;
    float angIntegral = 0.0f;
    float prevThrottle = 0.0f;
    int settleTicks = 0;

    while (!this->cancelRequested.load())
    {
        uint32_t now = pros::millis();
        if (now - start >= budget) break;

        float dtMs = static_cast<float>(now - prevTime);
        if (dtMs < 1.0f) dtMs = NOMINAL_DT_MS;
        prevTime = now;
        float dtScale = std::clamp(dtMs / NOMINAL_DT_MS, 0.5f, 3.0f);
        float dtSec = dtMs / 1000.0f;

        PoseF pose = toPoseF(this->getPose());
        float dx = pose.x - startPose.x;
        float dy = pose.y - startPose.y;
        float projDist = dx * dirX + dy * dirY;
        float signedTraveled = goReverse ? -projDist : projDist;
        float error = targetDist - signedTraveled;

        float rawLatDeriv = (error - prevError) / dtScale;
        prevError = error;
        filteredLatDeriv = 0.40f * rawLatDeriv + 0.60f * filteredLatDeriv;

        if (std::fabs(error) < 2.5f)
        {
            latIntegral += error * dtSec;
        }
        else
        {
            latIntegral = 0.0f;
        }
        latIntegral = std::clamp(latIntegral, -20.0f, 20.0f);

        if (std::fabs(error) <= settleTol && std::fabs(filteredLatDeriv) < 0.06f)
        {
            settleTicks++;
        }
        else
        {
            settleTicks = 0;
        }

        if (settleTicks >= 4)
        {
            break;
        }

        float rawLatOut = (latKp * error) + (latKi * latIntegral) + (latKd * filteredLatDeriv);
        rawLatOut = std::clamp(rawLatOut, -maxSpd, maxSpd);

        if (activeSlew > 0.0f)
        {
            float prevMag = std::fabs(prevThrottle);
            float rawMag = std::fabs(rawLatOut);
            if ((rawLatOut * prevThrottle >= 0.0f) && rawMag > prevMag)
            {
                float allowedMag = prevMag + activeSlew * dtScale;
                if (rawMag > allowedMag)
                {
                    rawLatOut = (rawLatOut >= 0.0f) ? allowedMag : -allowedMag;
                }
            }
        }
        prevThrottle = rawLatOut;

        if (std::fabs(error) > 0.65f && std::fabs(rawLatOut) < 14.0f)
        {
            rawLatOut = (rawLatOut >= 0.0f) ? 14.0f : -14.0f;
        }

        float signedLatOut = goReverse ? -rawLatOut : rawLatOut;

        float angErr = headingError(targetHeading, pose.theta);
        float rawAngDeriv = -wrapAngle180(pose.theta - prevHeading) / dtScale;
        prevHeading = pose.theta;
        filteredAngDeriv = 0.35f * rawAngDeriv + 0.65f * filteredAngDeriv;

        if (std::fabs(angErr) < 3.5f)
        {
            angIntegral += angErr * dtSec;
        }
        else
        {
            angIntegral = 0.0f;
        }
        angIntegral = std::clamp(angIntegral, -20.0f, 20.0f);

        float turnOut = (angKp * angErr) + (angKi * angIntegral) + (angKd * filteredAngDeriv);
        turnOut = std::clamp(turnOut, -cfg.maxTurn, cfg.maxTurn);

        float leftPower = signedLatOut + turnOut;
        float rightPower = signedLatOut - turnOut;
        float peak = std::max(std::fabs(leftPower), std::fabs(rightPower));
        if (peak > 127.0f)
        {
            float scale = 127.0f / peak;
            leftPower *= scale;
            rightPower *= scale;
        }

        int leftCmd = static_cast<int>(leftPower + (leftPower >= 0.0f ? 0.5f : -0.5f));
        int rightCmd = static_cast<int>(rightPower + (rightPower >= 0.0f ? 0.5f : -0.5f));
        this->tank(leftCmd, rightCmd, true);
        pros::delay(10);
    }

    this->setBrakeMode(pros::E_MOTOR_BRAKE_BRAKE);
    this->tank(0, 0, true);
    this->driftActive.store(false);
}

void DriftChassis::cancel_drift()
{
    this->cancelRequested.store(true);
    this->ezMotionDeadlineMs.store(0);
    this->drive_mode_set(ez::DISABLE);
}

bool DriftChassis::isInMotion() const
{
    return this->driftActive.load() || (const_cast<DriftChassis*>(this)->drive_mode_get() != ez::DISABLE);
}

void DriftChassis::waitUntilDone()
{
    while (this->isInMotion())
    {
        if (!this->driftActive.load())
        {
            uint32_t deadline = this->ezMotionDeadlineMs.load();
            if (deadline != 0 && static_cast<int32_t>(pros::millis() - deadline) >= 0)
            {
                this->drive_mode_set(ez::DISABLE);
                break;
            }
        }
        pros::delay(10);
    }
    this->ezMotionDeadlineMs.store(0);
}

bool DriftChassis::is_ez_path_file(const std::string& filename) const
{
    if (filename.empty()) return false;
    FILE* fp = std::fopen(filename.c_str(), "r");
    if (fp == nullptr && filename[0] != '/')
    {
        std::string usdPath = "/usd/" + filename;
        fp = std::fopen(usdPath.c_str(), "r");
    }
    if (fp == nullptr && filename[0] != '/')
    {
        std::string staticPath = "static/" + filename;
        fp = std::fopen(staticPath.c_str(), "r");
    }
    if (fp == nullptr) return false;

    char line[256];
    int checked = 0;
    bool found = false;
    while (checked < 64 && std::fgets(line, sizeof(line), fp) != nullptr)
    {
        char* p = line;
        while (*p != '\0' && std::isspace(static_cast<unsigned char>(*p))) p++;
        if (*p == '\0' || *p == '#') continue;
        checked++;
        if (std::strncmp(p, "EZ_PATH", 7) == 0 || std::strncmp(p, "WAYPOINT", 8) == 0)
        {
            found = true;
            break;
        }
    }
    std::fclose(fp);
    return found;
}

EzLoadedPath DriftChassis::load_ez_path(const std::string& filename) const
{
    EzLoadedPath result;
    result.name = filename;
    if (filename.empty()) return result;

    FILE* fp = std::fopen(filename.c_str(), "r");
    if (fp == nullptr && filename[0] != '/')
    {
        std::string usdPath = "/usd/" + filename;
        fp = std::fopen(usdPath.c_str(), "r");
    }
    if (fp == nullptr && filename[0] != '/')
    {
        std::string staticPath = "static/" + filename;
        fp = std::fopen(staticPath.c_str(), "r");
    }
    if (fp == nullptr) return result;

    struct BezSeg {
        float x0, y0, cx0, cy0, cx1, cy1, x1, y1;
        int speed;
        bool rev;
    };
    std::vector<BezSeg> bezierFallback;

    char line[256];
    while (std::fgets(line, sizeof(line), fp) != nullptr)
    {
        char* p = line;
        while (*p != '\0' && std::isspace(static_cast<unsigned char>(*p))) p++;
        if (*p == '\0' || *p == '#') continue;

        for (char* c = p; *c != '\0'; ++c)
        {
            if (*c == ',' || *c == ';' || *c == '\t') *c = ' ';
        }

        if (std::isalpha(static_cast<unsigned char>(*p)))
        {
            char tag[32] = {0};
            if (std::sscanf(p, "%31s", tag) != 1) continue;

            if (std::strcmp(tag, "EZ_PATH") == 0)
            {
                char modeBuf[32] = {0};
                int slewInt = 1;
                float la = 11.0f;
                float sp = 0.75f;
                int revInt = 0;
                int n = std::sscanf(p, "%31s %31s %d %f %f %d", tag, modeBuf, &slewInt, &la, &sp, &revInt);
                if (n >= 2)
                {
                    result.isBezier = (modeBuf[0] == 'B' || modeBuf[0] == 'b' || modeBuf[0] == '1');
                }
                if (n >= 3) result.slew = (slewInt != 0);
                if (n >= 4 && la > 0.5f) result.lookahead = std::clamp(la, 2.0f, 30.0f);
                if (n >= 5 && sp > 0.1f) result.spacing = std::clamp(sp, 0.25f, 6.0f);
                continue;
            }

            if (std::strcmp(tag, "START") == 0)
            {
                float sx = 0.0f, sy = 0.0f, st = 0.0f;
                int n = std::sscanf(p, "%31s %f %f %f", tag, &sx, &sy, &st);
                if (n >= 3)
                {
                    result.hasStartPose = true;
                    result.startX = sx;
                    result.startY = sy;
                    result.startTheta = (n >= 4) ? st : 0.0f;
                }
                continue;
            }

            if (std::strcmp(tag, "WAYPOINT") == 0 || std::strcmp(tag, "WP") == 0)
            {
                float wx = 0.0f, wy = 0.0f;
                int wspd = 110;
                char dirBuf[16] = "fwd";
                char thBuf[24] = "NONE";
                int wslew = 1;
                int n = std::sscanf(p, "%31s %f %f %d %15s %23s %d", tag, &wx, &wy, &wspd, dirBuf, thBuf, &wslew);
                if (n >= 3)
                {
                    EzPathWaypoint wp;
                    wp.x = wx;
                    wp.y = wy;
                    wp.speed = (n >= 4) ? std::clamp(std::abs(wspd), 1, 127) : 110;
                    wp.direction = (dirBuf[0] == 'r' || dirBuf[0] == 'R' || dirBuf[0] == '1') ? ez::rev : ez::fwd;
                    if (n >= 6)
                    {
                        char* endPtr = nullptr;
                        float thVal = std::strtof(thBuf, &endPtr);
                        if (endPtr != thBuf && *endPtr == '\0' && std::isfinite(thVal))
                        {
                            wp.theta = thVal;
                            wp.hasTheta = true;
                        }
                    }
                    wp.slew = (n >= 7) ? (wslew != 0) : result.slew;
                    result.waypoints.push_back(wp);
                }
                continue;
            }

            if (tag[0] == 'B' || tag[0] == 'b')
            {
                float x0 = 0.0f, y0 = 0.0f, cx0 = 0.0f, cy0 = 0.0f, cx1 = 0.0f, cy1 = 0.0f, x1 = 0.0f, y1 = 0.0f;
                float spd = 110.0f;
                int revInt = 0;
                int n = std::sscanf(p, "%31s %f %f %f %f %f %f %f %f %f %d", tag, &x0, &y0, &cx0, &cy0, &cx1, &cy1, &x1, &y1, &spd, &revInt);
                if (n >= 9)
                {
                    bezierFallback.push_back({x0, y0, cx0, cy0, cx1, cy1, x1, y1, std::clamp(static_cast<int>(std::fabs(spd)), 5, 127), revInt != 0});
                }
                continue;
            }
        }
        else
        {
            float c0 = 0.0f, c1 = 0.0f, c2 = 110.0f;
            int n = std::sscanf(p, "%f %f %f", &c0, &c1, &c2);
            if (n >= 2)
            {
                EzPathWaypoint wp;
                wp.x = c0;
                wp.y = c1;
                wp.speed = (n >= 3) ? std::clamp(static_cast<int>(std::fabs(c2)), 1, 127) : 110;
                result.waypoints.push_back(wp);
            }
        }
    }
    std::fclose(fp);

    if (result.waypoints.empty() && !bezierFallback.empty())
    {
        result.isBezier = true;
        for (size_t s = 0; s < bezierFallback.size(); ++s)
        {
            const auto& seg = bezierFallback[s];
            int steps = 16;
            for (int i = 0; i <= steps; ++i)
            {
                if (s > 0 && i == 0) continue;
                if (i == 0 && s == 0) continue;
                float u = static_cast<float>(i) / static_cast<float>(steps);
                float mu = 1.0f - u;
                float mu2 = mu * mu;
                float u2 = u * u;
                float x = (mu2 * mu) * seg.x0 + 3.0f * (mu2 * u) * seg.cx0 + 3.0f * (mu * u2) * seg.cx1 + (u2 * u) * seg.x1;
                float y = (mu2 * mu) * seg.y0 + 3.0f * (mu2 * u) * seg.cy0 + 3.0f * (mu * u2) * seg.cy1 + (u2 * u) * seg.y1;
                EzPathWaypoint wp;
                wp.x = x;
                wp.y = y;
                wp.speed = seg.speed;
                wp.direction = seg.rev ? ez::rev : ez::fwd;
                wp.slew = result.slew;
                result.waypoints.push_back(wp);
            }
        }
    }

    return result;
}

void DriftChassis::execute_ez_loaded_path(const EzLoadedPath& pathData, int timeout, int chainIndex, bool isLastPath, bool setStartPose)
{
    if (pathData.waypoints.empty())
    {
        if (isLastPath) this->driftActive.store(false);
        return;
    }

    if (setStartPose && pathData.hasStartPose)
    {
        this->odom_xyt_set(static_cast<double>(pathData.startX),
                           static_cast<double>(pathData.startY),
                           static_cast<double>(pathData.startTheta));
    }

    std::vector<EzPathWaypoint> pts = pathData.waypoints;
    if (pts.size() > 220)
    {
        std::vector<EzPathWaypoint> thinned;
        thinned.reserve(220);
        double stride = static_cast<double>(pts.size() - 1) / 200.0;
        thinned.push_back(pts.front());
        double nextPick = stride;
        for (size_t i = 1; i + 1 < pts.size(); ++i)
        {
            bool dirChange = (pts[i].direction != pts[i - 1].direction) || (pts[i].direction != pts[i + 1].direction);
            if (dirChange || pts[i].hasTheta || static_cast<double>(i) >= nextPick)
            {
                thinned.push_back(pts[i]);
                while (nextPick <= static_cast<double>(i)) nextPick += stride;
            }
        }
        thinned.push_back(pts.back());
        pts = std::move(thinned);
    }

    float totalLen = 0.0f;
    std::vector<float> distAlong(pts.size(), 0.0f);
    for (size_t i = 1; i < pts.size(); ++i)
    {
        totalLen += std::hypot(pts[i].x - pts[i - 1].x, pts[i].y - pts[i - 1].y);
        distAlong[i] = totalLen;
    }

    float prevSpacing = static_cast<float>(this->odom_path_spacing_get());
    double prevLookahead = this->odom_look_ahead_get();
    float safeSpacing = std::max(pathData.spacing, totalLen / 400.0f);
    this->odom_path_spacing_set(static_cast<double>(safeSpacing));
    this->odom_look_ahead_set(static_cast<double>(pathData.lookahead));

    struct ChunkRange {
        size_t start;
        size_t end;
    };
    std::vector<ChunkRange> chunks;
    size_t cStart = 0;
    for (size_t i = 1; i < pts.size(); ++i)
    {
        if (pts[i].direction != pts[cStart].direction || (i - cStart) >= 180)
        {
            chunks.push_back({cStart, i - 1});
            cStart = i;
        }
    }
    chunks.push_back({cStart, pts.size() - 1});

    for (size_t cIdx = 0; cIdx < chunks.size(); ++cIdx)
    {
        if (this->cancelRequested.load()) break;

        const ChunkRange& cr = chunks[cIdx];
        bool isLastChunk = (cIdx + 1 >= chunks.size());

        std::vector<ez::united_odom> movements;
        movements.reserve(cr.end - cr.start + 1);
        for (size_t k = cr.start; k <= cr.end; ++k)
        {
            const EzPathWaypoint& wp = pts[k];
            ez::united_odom uo;
            uo.target.x = static_cast<double>(wp.x) * okapi::inch;
            uo.target.y = static_cast<double>(wp.y) * okapi::inch;
            uo.target.theta = wp.hasTheta ? (static_cast<double>(wp.theta) * okapi::degree) : ez::p_ANGLE_NOT_SET;
            uo.drive_direction = wp.direction;
            uo.max_xy_speed = std::clamp(wp.speed, 1, 127);
            uo.turn_behavior = ez::shortest;
            movements.push_back(uo);
        }

        std::atomic<bool> chunkDone{false};
        pros::Task* monitorTask = nullptr;
        if (chainIndex >= 0 && (this->onWaypointHitCb || !this->pathActions.empty()))
        {
            size_t watchStart = cr.start;
            size_t watchEnd = cr.end;
            monitorTask = new pros::Task([this, &pts, &distAlong, &chunkDone, chainIndex, watchStart, watchEnd]()
            {
                size_t curIdx = watchStart;
                while (!chunkDone.load() && !this->cancelRequested.load())
                {
                    ez::pose p = this->odom_pose_get();
                    float px = static_cast<float>(p.x);
                    float py = static_cast<float>(p.y);
                    size_t bestIdx = curIdx;
                    float bestD2 = 1e9f;
                    size_t scanLim = std::min(watchEnd, curIdx + 16);
                    for (size_t k = curIdx; k <= scanLim; ++k)
                    {
                        float dx = pts[k].x - px;
                        float dy = pts[k].y - py;
                        float d2 = dx * dx + dy * dy;
                        if (d2 < bestD2)
                        {
                            bestD2 = d2;
                            bestIdx = k;
                        }
                    }
                    if (bestIdx != curIdx)
                    {
                        curIdx = bestIdx;
                        if (this->onWaypointHitCb)
                        {
                            RamsetePoint rp(0.0f, pts[curIdx].x, pts[curIdx].y, pts[curIdx].theta, static_cast<float>(pts[curIdx].speed), 0.0f, 0.0f);
                            this->onWaypointHitCb(chainIndex, curIdx, rp);
                        }
                    }
                    float traveled = distAlong[curIdx];
                    for (auto& act : this->pathActions)
                    {
                        if (act.pathIndex == chainIndex && !act.executed)
                        {
                            if (act.byPointIndex && curIdx >= act.pointIndex)
                            {
                                act.executed = true;
                                act.action();
                            }
                            else if (!act.byPointIndex && traveled >= act.triggerDistance)
                            {
                                act.executed = true;
                                act.action();
                            }
                        }
                    }
                    pros::delay(10);
                }
            });
        }

        uint32_t safeDeadline = pros::millis() + static_cast<uint32_t>(std::max(timeout, 1));
        if (safeDeadline == 0) safeDeadline = 1;
        this->ezMotionDeadlineMs.store(safeDeadline);

        bool chunkSlew = pts[cr.start].slew;
        if (movements.size() == 1)
        {
            this->pid_odom_set(movements[0], chunkSlew);
        }
        else
        {
            this->pid_odom_set(movements, chunkSlew);
        }

        if (isLastChunk && (isLastPath || this->stopAtNextPathRequested.load()))
        {
            this->pid_wait();
        }
        else
        {
            this->pid_wait_quick_chain();
        }

        chunkDone.store(true);
        if (monitorTask != nullptr)
        {
            pros::delay(15);
            monitorTask->remove();
            delete monitorTask;
            monitorTask = nullptr;
        }

        if (!isLastChunk)
        {
            pros::delay(40);
        }
    }

    if (chainIndex >= 0)
    {
        for (auto& act : this->pathActions)
        {
            if (act.pathIndex == chainIndex && !act.executed)
            {
                act.executed = true;
                act.action();
            }
        }
    }

    this->odom_path_spacing_set(static_cast<double>(prevSpacing));
    this->odom_look_ahead_set(prevLookahead);

    if (isLastPath)
    {
        this->drive_mode_set(ez::DISABLE);
        this->setBrakeMode(pros::E_MOTOR_BRAKE_BRAKE);
        this->tank(0, 0, true);
        this->ezMotionDeadlineMs.store(0);
        this->driftActive.store(false);
    }
}

void DriftChassis::ez_follow_path(const char* filename, int timeout, bool async, bool setStartPose)
{
    if (filename == nullptr) return;
    this->ez_follow_path(std::string(filename), timeout, async, setStartPose);
}

void DriftChassis::ez_follow_path(const std::string& filename, int timeout, bool async, bool setStartPose)
{
    EzLoadedPath pathData = this->load_ez_path(filename);
    this->ez_follow_path(pathData, timeout, async, setStartPose);
}

void DriftChassis::ez_follow_path(const EzLoadedPath& pathData, int timeout, bool async, bool setStartPose)
{
    if (pathData.waypoints.empty()) return;

    int safeTimeout = std::max(timeout, 1);

    this->waitUntilDone();

    if (this->driftTaskPtr != nullptr)
    {
        delete this->driftTaskPtr;
        this->driftTaskPtr = nullptr;
    }

    this->cancelRequested.store(false);
    this->driftActive.store(true);

    if (async)
    {
        EzLoadedPath copy = pathData;
        this->driftTaskPtr = new pros::Task([this, copy, safeTimeout, setStartPose]()
            {
                this->execute_ez_loaded_path(copy, safeTimeout, -1, true, setStartPose);
            }
        );
        return;
    }

    this->execute_ez_loaded_path(pathData, safeTimeout, -1, true, setStartPose);
}

void DriftChassis::ez_follow_path_all(const std::vector<std::string>& files, bool async, int timeoutPerPath)
{
    this->follow_path_all(files, async, timeoutPerPath);
}

void DriftChassis::ez_follow_path_all(std::initializer_list<std::string> files, bool async, int timeoutPerPath)
{
    this->follow_path_all(files, async, timeoutPerPath);
}

void DriftChassis::ez_follow_path_all(std::initializer_list<const char*> files, bool async, int timeoutPerPath)
{
    this->follow_path_all(files, async, timeoutPerPath);
}

void DriftChassis::pid_wait()
{
    ez::Drive::pid_wait();
}

void DriftChassis::pid_wait_quick()
{
    ez::Drive::pid_wait_quick();
}

void DriftChassis::pid_wait_quick_chain()
{
    ez::Drive::pid_wait_quick_chain();
}

/** 
void DriftChassis::pid_wait()
{
    ez::Drive::pid_wait();
    adaptivePP.on_motion_end();
}

void DriftChassis::pid_wait_quick()
{
    ez::Drive::pid_wait_quick();
    adaptivePP.on_motion_end();
}

void DriftChassis::pid_wait_quick_chain()
{
    ez::Drive::pid_wait_quick_chain();
    adaptivePP.on_motion_end();
}
    */
