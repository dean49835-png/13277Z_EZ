#pragma once

#include "EZ-Template/api.hpp"
#include "pros/rtos.hpp"
#include "kalmanfilter.hpp"
#include <atomic>
#include <vector>
#include <string>
#include <initializer_list>
#include <functional>
#include <cmath>
#include <algorithm>

constexpr inline float to_in_f(double v) {
    return static_cast<float>(v);
}

constexpr inline float to_in_f(okapi::QLength v) {
    return static_cast<float>(v.convert(okapi::inch));
}

constexpr inline float to_deg_f(double v) {
    return static_cast<float>(v);
}

constexpr inline float to_deg_f(okapi::QAngle v) {
    return static_cast<float>(v.convert(okapi::degree));
}

struct DriftTarget {
    float x;
    float y;
    float theta;
    bool hasTheta;

    constexpr DriftTarget() : x(0.0f), y(0.0f), theta(0.0f), hasTheta(false) {}
    constexpr DriftTarget(float x, float y) : x(x), y(y), theta(0.0f), hasTheta(false) {}
    constexpr DriftTarget(float x, float y, float theta) : x(x), y(y), theta(theta), hasTheta(true) {}
    constexpr DriftTarget(okapi::QLength x, okapi::QLength y)
        : x(to_in_f(x)), y(to_in_f(y)), theta(0.0f), hasTheta(false) {}
    constexpr DriftTarget(okapi::QLength x, okapi::QLength y, float theta)
        : x(to_in_f(x)), y(to_in_f(y)), theta(theta), hasTheta(true) {}
    constexpr DriftTarget(okapi::QLength x, okapi::QLength y, okapi::QAngle theta)
        : x(to_in_f(x)), y(to_in_f(y)), theta(to_deg_f(theta)), hasTheta(true) {}
};

struct DriftWaypoint {
    DriftTarget target;
    int maxSpeed;
    bool reverse;
    double slew;
    double decelRate;
    float theta;
    bool hasTheta;
    bool chained;
    float exitRange;
    int minSpeed;

    constexpr DriftWaypoint(
        DriftTarget target,
        int maxSpeed = 127,
        bool reverse = false,
        double slewOrDecel = -1.0,
        float theta = NAN,
        bool chained = true,
        float exitRange = 7.5f,
        int minSpeed = 45
    )
        : target(target),
          maxSpeed(maxSpeed),
          reverse(reverse),
          slew(slewOrDecel),
          decelRate(slewOrDecel),
          theta((theta == theta) ? theta : target.theta),
          hasTheta((theta == theta) || target.hasTheta),
          chained(chained),
          exitRange(exitRange),
          minSpeed(minSpeed) {}

    constexpr DriftWaypoint(
        float x,
        float y,
        int maxSpeed = 127,
        bool reverse = false,
        double slewOrDecel = -1.0,
        float theta = NAN,
        bool chained = true,
        float exitRange = 7.5f,
        int minSpeed = 45
    )
        : target(x, y),
          maxSpeed(maxSpeed),
          reverse(reverse),
          slew(slewOrDecel),
          decelRate(slewOrDecel),
          theta((theta == theta) ? theta : 0.0f),
          hasTheta(theta == theta),
          chained(chained),
          exitRange(exitRange),
          minSpeed(minSpeed) {}

    constexpr DriftWaypoint(
        okapi::QLength x,
        okapi::QLength y,
        int maxSpeed = 127,
        bool reverse = false,
        double slewOrDecel = -1.0,
        float theta = NAN,
        bool chained = true,
        float exitRange = 7.5f,
        int minSpeed = 45
    )
        : target(to_in_f(x), to_in_f(y)),
          maxSpeed(maxSpeed),
          reverse(reverse),
          slew(slewOrDecel),
          decelRate(slewOrDecel),
          theta((theta == theta) ? theta : 0.0f),
          hasTheta(theta == theta),
          chained(chained),
          exitRange(exitRange),
          minSpeed(minSpeed) {}
};

struct RamsetePoint {
    float t;
    float x;
    float y;
    float theta;
    float v;
    float omega;
    float accel;

    constexpr RamsetePoint(
        float t = 0.0f,
        float x = 0.0f,
        float y = 0.0f,
        float theta = 0.0f,
        float v = 0.0f,
        float omega = 0.0f,
        float accel = 0.0f
    )
        : t(t), x(x), y(y), theta(theta), v(v), omega(omega), accel(accel) {}
};

struct EzPathWaypoint {
    float x = 0.0f;
    float y = 0.0f;
    int speed = 110;
    ez::drive_directions direction = ez::fwd;
    float theta = 0.0f;
    bool hasTheta = false;
    bool slew = true;
};

struct EzLoadedPath {
    std::string name;
    bool isBezier = false;
    bool slew = true;
    float lookahead = 11.0f;
    float spacing = 0.75f;
    bool hasStartPose = false;
    float startX = 0.0f;
    float startY = 0.0f;
    float startTheta = 0.0f;
    std::vector<EzPathWaypoint> waypoints;
};

enum class DriftMode {
    Auto,
    AlwaysDrift,
    AlwaysLemLib
};

struct MoveToPointParams {
    bool forwards = true;
    float maxSpeed = 127.0f;
    float minSpeed = 0.0f;
    float earlyExitRange = 0.0f;
};

struct MoveToPoseParams {
    bool forwards = true;
    float horizontalDrift = 2.0f;
    float lead = 0.6f;
    float maxSpeed = 127.0f;
    float minSpeed = 0.0f;
    float earlyExitRange = 0.0f;
};

struct DriftConfig {
    DriftMode mode;
    float omniDriftThreshold;
    float cornerSlipGain;
    float cornerSlipCap;
    float cornerSpeedPenalty;
    float headingKp;
    float headingKd;
    float headingKi;
    float integralWindup;
    float integralCap;
    float settleRadius;
    float closeRadius;
    float lookBlendZone;
    float carrotLeadFraction;
    float exitSlipDecayFactor;
    float decelGain;
    float decelFloor;
    float maxSlewPerTick;
    float maxTurn;
    int intermediateStopMs;
    float ramseteB;
    float ramseteZeta;
    float ramseteMaxVelInPerSec;
    float ramseteTrackWidth;
    float ramseteScrubFactor;
    float ramseteSlipGain;
    float ramseteKs;
    float ramseteKa;
    float ramseteKv;
    float ramseteMaxAccel;
    float ramseteMaxDecel;
    float ramseteMaxLatAccel;
    float horizontalDrift;

    constexpr DriftConfig()
        : mode(DriftMode::Auto),
          omniDriftThreshold(5.0f),
          cornerSlipGain(0.22f),
          cornerSlipCap(16.0f),
          cornerSpeedPenalty(0.38f),
          headingKp(2.10f),
          headingKd(16.0f),
          headingKi(0.0f),
          integralWindup(15.0f),
          integralCap(30.0f),
          settleRadius(1.5f),
          closeRadius(7.5f),
          lookBlendZone(2.5f),
          carrotLeadFraction(0.85f),
          exitSlipDecayFactor(1.2f),
          decelGain(3.5f),
          decelFloor(22.0f),
          maxSlewPerTick(8.0f),
          maxTurn(72.0f),
          intermediateStopMs(50),
          ramseteB(2.0f),
          ramseteZeta(0.7f),
          ramseteMaxVelInPerSec(74.0f),
          ramseteTrackWidth(10.25f),
          ramseteScrubFactor(1.18f),
          ramseteSlipGain(0.035f),
          ramseteKs(11.5f),
          ramseteKa(0.15f),
          ramseteKv(0.0f),
          ramseteMaxAccel(90.0f),
          ramseteMaxDecel(85.0f),
          ramseteMaxLatAccel(48.0f),
          horizontalDrift(2.0f) {}
};

class DriftChassis : public ez::Drive {
public:
    using ez::Drive::Drive;

    DriftConfig driftConfig;

    void attach_localizer(KalmanFilter::Localization* loc);
    void set_alignment(Alignment mode);
    Alignment get_alignment() const;
    void calibrate(bool calibrateImu = true);
    ez::pose getPose(bool radians = false) const;
    void setPose(float x, float y, float theta, bool radians = false);
    void setPose(ez::pose pose, bool radians = false);
    void tank(int left, int right, bool disableDrive = false);
    void setBrakeMode(pros::motor_brake_mode_e_t mode);

    void moveToPoint(float x, float y, int timeout, MoveToPointParams params = {}, bool async = true);
    void moveToPoint(okapi::QLength x, okapi::QLength y, int timeout, MoveToPointParams params = {}, bool async = true);
    void moveToPose(float x, float y, float theta, int timeout, MoveToPoseParams params = {}, bool async = true);
    void moveToPose(okapi::QLength x, okapi::QLength y, float theta, int timeout, MoveToPoseParams params = {}, bool async = true);
    void turnToHeading(float theta, int timeout, int maxSpeed = 90, bool async = true);
    void turnToPoint(float x, float y, int timeout, bool forwards = true, int maxSpeed = 90, bool async = true);
    void turnToPoint(okapi::QLength x, okapi::QLength y, int timeout, bool forwards = true, int maxSpeed = 90, bool async = true);

    void move_to_point(float x, float y, int timeout, MoveToPointParams params = {}, bool async = true);
    void move_to_point(std::initializer_list<DriftWaypoint> waypoints, int timeout = 10000, bool async = false);
    void move_to_point(const std::vector<DriftWaypoint>& waypoints, int timeout = 10000, bool async = false);
    void follow_path(std::initializer_list<DriftWaypoint> waypoints, int timeout = 10000, bool async = false);
    void follow_path(const std::vector<DriftWaypoint>& waypoints, int timeout = 10000, bool async = false);
    void follow_path(const char* filename, int timeout = 15000, bool async = false, bool reverse = false);
    void follow_path(const std::string& filename, int timeout = 15000, bool async = false, bool reverse = false);
    void pid_follow_path(std::initializer_list<DriftWaypoint> waypoints, int timeout = 10000, bool async = false);
    void pid_follow_path(const std::vector<DriftWaypoint>& waypoints, int timeout = 10000, bool async = false);
    void drive_forward(float distance, int velocity = 127, bool reverse = false, double slew = -1.0, int timeout = 5000, bool async = false);
    void drive_forward(okapi::QLength distance, int velocity = 127, bool reverse = false, double slew = -1.0, int timeout = 5000, bool async = false);
    void follow_drift_path(const std::vector<DriftWaypoint>& waypoints, int timeout = 10000);
    void follow_pid_path(const std::vector<DriftWaypoint>& waypoints, int timeout = 10000);
    void follow_path(const std::vector<RamsetePoint>& points, int timeout = 15000, bool reverse = false);
    std::vector<RamsetePoint> load_path(const std::string& filename) const;

    EzLoadedPath load_ez_path(const std::string& filename) const;
    void ez_follow_path(const char* filename, int timeout = 15000, bool async = false, bool setStartPose = false);
    void ez_follow_path(const std::string& filename, int timeout = 15000, bool async = false, bool setStartPose = false);
    void ez_follow_path(const EzLoadedPath& pathData, int timeout = 15000, bool async = false, bool setStartPose = false);
    void ez_follow_path_all(const std::vector<std::string>& files, bool async = false, int timeoutPerPath = 15000);
    void ez_follow_path_all(std::initializer_list<std::string> files, bool async = false, int timeoutPerPath = 15000);
    void ez_follow_path_all(std::initializer_list<const char*> files, bool async = false, int timeoutPerPath = 15000);

    struct PathActionTrigger {
        int pathIndex;
        float triggerDistance;
        size_t pointIndex;
        bool byPointIndex;
        std::function<void()> action;
        bool executed;
    };

    void follow_path_all(const std::vector<std::string>& files, bool async = false, int timeoutPerPath = 15000);
    void follow_path_all(std::initializer_list<std::string> files, bool async = false, int timeoutPerPath = 15000);
    void follow_path_all(std::initializer_list<const char*> files, bool async = false, int timeoutPerPath = 15000);

    void stop_at_next_path();
    void resume_path_all(bool async = false, int timeoutPerPath = 15000);
    int get_current_path_index() const;
    int get_total_path_count() const;
    void skip_to_path(int index);

    void on_path_start(std::function<void(int index, const std::string& filename)> callback);
    void on_path_complete(std::function<void(int index, const std::string& filename)> callback);
    void on_waypoint_hit(std::function<void(int pathIndex, size_t pointIndex, const RamsetePoint& pt)> callback);
    void add_waypoint_action(int pathIndex, float distanceInches, std::function<void()> action);
    void add_point_action(int pathIndex, size_t pointIndex, std::function<void()> action);
    void add_path_start_action(int pathIndex, std::function<void()> action);
    void clear_path_actions();

    void cancel_drift();
    bool isOmniWheels() const;
    bool isInMotion() const;
    void waitUntilDone();
    void pid_wait();
    void pid_wait_quick();
    void pid_wait_quick_chain();

private:
    void run_path(const std::vector<DriftWaypoint>& waypoints, int timeout);
    void run_pid_path(const std::vector<DriftWaypoint>& waypoints, int timeout);
    void run_path(const std::vector<RamsetePoint>& points, int timeout, bool reverse);
    void run_path_chain(int timeoutPerPath);
    void execute_single_chain_path(const std::vector<RamsetePoint>& points, int timeout, bool reverse, int chainIndex, bool isLastPath);
    void execute_ez_loaded_path(const EzLoadedPath& pathData, int timeout, int chainIndex, bool isLastPath, bool setStartPose);
    bool is_ez_path_file(const std::string& filename) const;
    void run_drive_forward(float distance, int velocity, bool reverse, double slew, int timeout);
    void run_lemlib_fallback(const std::vector<DriftWaypoint>& waypoints, int timeout);

    std::vector<std::string> chainFiles;
    std::atomic<int> currentChainIndex{0};
    std::atomic<bool> stopAtNextPathRequested{false};
    std::function<void(int, const std::string&)> onPathStartCb = nullptr;
    std::function<void(int, const std::string&)> onPathCompleteCb = nullptr;
    std::function<void(int, size_t, const RamsetePoint&)> onWaypointHitCb = nullptr;
    std::vector<PathActionTrigger> pathActions;

    std::atomic<bool> driftActive{false};
    std::atomic<bool> cancelRequested{false};
    std::atomic<Alignment> alignmentMode{CUSTOM_POSITION};
    std::atomic<bool> calibrated{false};
    std::atomic<uint32_t> ezMotionDeadlineMs{0};
    KalmanFilter::Localization* localizerPtr = nullptr;
    pros::Task* driftTaskPtr = nullptr;
};

extern DriftChassis chassis;
