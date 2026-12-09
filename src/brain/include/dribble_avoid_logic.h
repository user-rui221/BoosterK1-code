#pragma once

#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

namespace dribble_avoid
{

struct Point2
{
    double x = 0.0;
    double y = 0.0;
};

struct ObstaclePoint
{
    Point2 pos_robot;
    double confidence = 0.0;
};

struct Config
{
    std::string obstacle_source = "both"; // "vision" | "depth" | "both"
    double vision_min_confidence = 35.0;
    double depth_min_points = 5.0;
    double ball_exclude_radius = 0.25;

    double base_dir_rad = 0.0;
    double detect_dist = 2.0;
    double corridor_half_width = 0.55;
    double avoid_angle_rad = 40.0 * M_PI / 180.0;
    double avoid_hold_msec = 2500.0;
    int preferred_side = 1; // +1 = left, -1 = right

    double chase_threshold = 0.85;
    double align_tolerance_rad = 15.0 * M_PI / 180.0;
    double push_max_range = 0.80;
    double backup_range = 0.28;

    double emergency_sidestep_dist = 0.45;
    double emergency_sidestep_half_width = 0.30;
    double push_moved_threshold = 0.30;
    double push_clear_lateral_margin = 0.45;

    bool enable_return_heading = false;
    double return_heading_tol_rad = 10.0 * M_PI / 180.0;
    double return_heading_timeout_msec = 3500.0;
    double push_max_msec = 1500.0;
};

struct Input
{
    bool ball_known = false;
    bool ball_detected = false;
    double ball_range = 0.0;
    double ball_yaw_robot = 0.0;
    Point2 ball_robot;
    Point2 ball_field;

    Point2 robot_field;
    double robot_theta_field = 0.0;
    double robot_ball_angle_field = 0.0;

    std::string last_decision;
    double now_msec = 0.0;

    std::vector<ObstaclePoint> vision_obstacles;
    std::vector<ObstaclePoint> depth_obstacles;
};

struct State
{
    bool avoid_active = false;
    int avoid_side = 0; // +1 = left, -1 = right, 0 = none
    double avoid_until_msec = 0.0;

    bool has_last_obstacle = false;
    Point2 last_obstacle_field;

    bool has_push_start_ball = false;
    Point2 push_start_ball_field;

    bool has_last_delta_dir = false;
    double last_delta_dir = 0.0;

    bool has_last_tick = false;
    double last_tick_msec = 0.0;

    bool has_push_start_time = false;
    double push_start_msec = 0.0;
    bool returning_heading = false;
    double return_start_msec = 0.0;
};

struct Output
{
    std::string decision = "find";
    double kick_dir_field = 0.0;
    bool avoid_active = false;
    std::string avoid_side = "none"; // "left" | "right" | "none"

    bool frontal_blocked = false;
    double nearest_blocker_dist = 1e9;
    int active_obstacle_count = 0;
};

inline double wrapPi(double angle)
{
    return std::atan2(std::sin(angle), std::cos(angle));
}

inline double clampVal(double val, double lo, double hi)
{
    return std::max(lo, std::min(hi, val));
}

inline double rayClearance(const std::vector<Point2> &obstacles, double rayAngleRobot, double maxDist)
{
    const double cosA = std::cos(rayAngleRobot);
    const double sinA = std::sin(rayAngleRobot);
    double minClear = maxDist + 0.5;
    for (const auto &p : obstacles)
    {
        const double proj = p.x * cosA + p.y * sinA;
        const double perp = std::fabs(-p.x * sinA + p.y * cosA);
        if (proj > 0.15 && perp < 0.45 && proj < minClear)
        {
            minClear = proj;
        }
    }
    return minClear;
}

inline Output evaluate(const Config &cfg, const Input &in, State &st)
{
    Output out;

    // Reset latched memory if simulation/ROS clock jumped backwards.
    if (st.has_last_tick && in.now_msec < st.last_tick_msec - 100.0)
    {
        st = State{};
    }
    const double prevTickMsec = st.last_tick_msec;
    const bool hadLastTick = st.has_last_tick;
    st.last_tick_msec = in.now_msec;
    st.has_last_tick = true;

    const bool useVision = (cfg.obstacle_source == "vision" || cfg.obstacle_source == "both");
    const bool useDepth = (cfg.obstacle_source == "depth" || cfg.obstacle_source == "both" || (!useVision));

    std::vector<Point2> activeObstacles;
    if (useVision)
    {
        for (const auto &obs : in.vision_obstacles)
        {
            if (obs.confidence < cfg.vision_min_confidence)
                continue;
            if (obs.pos_robot.x <= 0.15)
                continue;
            if (std::hypot(obs.pos_robot.x, obs.pos_robot.y) > cfg.detect_dist + 0.5)
                continue;
            activeObstacles.push_back(obs.pos_robot);
        }
    }
    if (useDepth)
    {
        for (const auto &obs : in.depth_obstacles)
        {
            if (obs.confidence < cfg.depth_min_points)
                continue;
            if (obs.pos_robot.x <= 0.15)
                continue;
            if (std::hypot(obs.pos_robot.x, obs.pos_robot.y) > cfg.detect_dist + 0.5)
                continue;
            if (in.ball_known &&
                std::hypot(obs.pos_robot.x - in.ball_robot.x, obs.pos_robot.y - in.ball_robot.y) < cfg.ball_exclude_radius)
            {
                continue;
            }
            activeObstacles.push_back(obs.pos_robot);
        }
    }
    out.active_obstacle_count = static_cast<int>(activeObstacles.size());

    const double forwardR = wrapPi(cfg.base_dir_rad - in.robot_theta_field);
    const double cosF = std::cos(forwardR);
    const double sinF = std::sin(forwardR);

    bool frontalBlocked = false;
    double nearestBlockerDist = 1e9;
    double nearestBlockerLateral = 0.0;
    Point2 nearestBlockerRobot;

    for (const auto &p : activeObstacles)
    {
        const double along = p.x * cosF + p.y * sinF;
        const double lateral = -p.x * sinF + p.y * cosF;
        if (along >= 0.20 && along <= cfg.detect_dist && std::fabs(lateral) <= cfg.corridor_half_width)
        {
            frontalBlocked = true;
            if (along < nearestBlockerDist)
            {
                nearestBlockerDist = along;
                nearestBlockerLateral = lateral;
                nearestBlockerRobot = p;
            }
        }
    }
    out.frontal_blocked = frontalBlocked;
    out.nearest_blocker_dist = nearestBlockerDist;

    const double leftClear = rayClearance(activeObstacles, wrapPi(forwardR + cfg.avoid_angle_rad), cfg.detect_dist);
    const double rightClear = rayClearance(activeObstacles, wrapPi(forwardR - cfg.avoid_angle_rad), cfg.detect_dist);

    if (st.returning_heading)
    {
        const double err = wrapPi(cfg.base_dir_rad - in.robot_theta_field);
        const double elapsed = in.now_msec - st.return_start_msec;
        if (std::fabs(err) <= cfg.return_heading_tol_rad || elapsed >= cfg.return_heading_timeout_msec)
        {
            st.returning_heading = false;
            st.avoid_active = false;
            st.avoid_side = 0;
            st.avoid_until_msec = 0.0;
            st.has_push_start_ball = false;
            st.has_push_start_time = false;
        }
        else
        {
            out.avoid_active = true;
            out.avoid_side = (st.avoid_side > 0) ? "left" : ((st.avoid_side < 0) ? "right" : "none");
            out.kick_dir_field = wrapPi(cfg.base_dir_rad);
            out.decision = "turn_back";
            return out;
        }
    }

    // Release avoidance promptly once a diagonal push moves the ball past/clear of the obstacle.
    if (in.last_decision == "push_avoid" && st.avoid_active)
    {
        bool pushDone = false;
        if (!frontalBlocked && st.has_push_start_ball && in.ball_known)
        {
            const double moved = std::hypot(in.ball_field.x - st.push_start_ball_field.x,
                                            in.ball_field.y - st.push_start_ball_field.y);
            bool pastOrClear = !st.has_last_obstacle;
            if (st.has_last_obstacle)
            {
                const double dx = in.ball_field.x - st.last_obstacle_field.x;
                const double dy = in.ball_field.y - st.last_obstacle_field.y;
                const double cosB = std::cos(cfg.base_dir_rad);
                const double sinB = std::sin(cfg.base_dir_rad);
                const double ballAhead = dx * cosB + dy * sinB;
                const double ballLat = -dx * sinB + dy * cosB;
                if (std::fabs(ballLat) >= cfg.push_clear_lateral_margin || ballAhead > 0.20)
                {
                    pastOrClear = true;
                }
            }
            if (moved >= cfg.push_moved_threshold && pastOrClear)
            {
                pushDone = true;
            }
        }
        if (cfg.enable_return_heading && st.has_push_start_time)
        {
            const double pushElapsed = in.now_msec - st.push_start_msec;
            if (pushElapsed >= cfg.push_max_msec ||
                (pushElapsed >= 450.0 && (!in.ball_detected || !in.ball_known || in.ball_range > cfg.push_max_range)))
            {
                pushDone = true;
            }
        }
        if (pushDone)
        {
            st.has_push_start_ball = false;
            st.has_push_start_time = false;
            if (cfg.enable_return_heading &&
                std::fabs(wrapPi(cfg.base_dir_rad - in.robot_theta_field)) > cfg.return_heading_tol_rad)
            {
                st.returning_heading = true;
                st.return_start_msec = in.now_msec;
                out.avoid_active = true;
                out.avoid_side = (st.avoid_side > 0) ? "left" : ((st.avoid_side < 0) ? "right" : "none");
                out.kick_dir_field = wrapPi(cfg.base_dir_rad);
                out.decision = "turn_back";
                return out;
            }
            st.avoid_active = false;
            st.avoid_side = 0;
        }
    }

    if (frontalBlocked)
    {
        const double cosR = std::cos(in.robot_theta_field);
        const double sinR = std::sin(in.robot_theta_field);
        st.last_obstacle_field.x = in.robot_field.x + nearestBlockerRobot.x * cosR - nearestBlockerRobot.y * sinR;
        st.last_obstacle_field.y = in.robot_field.y + nearestBlockerRobot.x * sinR + nearestBlockerRobot.y * cosR;
        st.has_last_obstacle = true;
        st.avoid_until_msec = in.now_msec + cfg.avoid_hold_msec;

        if (!st.avoid_active || st.avoid_side == 0)
        {
            if (std::fabs(leftClear - rightClear) > 0.25)
            {
                st.avoid_side = (leftClear > rightClear) ? 1 : -1;
            }
            else if (std::fabs(nearestBlockerLateral) > 0.05)
            {
                st.avoid_side = (nearestBlockerLateral > 0.0) ? -1 : 1;
            }
            else
            {
                st.avoid_side = (cfg.preferred_side >= 0) ? 1 : -1;
            }
        }
        else
        {
            const double chosenClear = (st.avoid_side > 0) ? leftClear : rightClear;
            const double otherClear = (st.avoid_side > 0) ? rightClear : leftClear;
            if (chosenClear < 0.70 && otherClear > chosenClear + 0.50)
            {
                st.avoid_side = -st.avoid_side;
            }
        }
        st.avoid_active = true;
    }
    else if (st.avoid_active)
    {
        bool memStillBlocking = false;
        if (st.has_last_obstacle)
        {
            const double dx = st.last_obstacle_field.x - in.robot_field.x;
            const double dy = st.last_obstacle_field.y - in.robot_field.y;
            const double cosB = std::cos(cfg.base_dir_rad);
            const double sinB = std::sin(cfg.base_dir_rad);
            const double memAlong = dx * cosB + dy * sinB;
            const double memLat = -dx * sinB + dy * cosB;
            memStillBlocking = (memAlong >= 0.15 && memAlong <= cfg.detect_dist &&
                                std::fabs(memLat) <= cfg.corridor_half_width);
        }
        if (in.now_msec >= st.avoid_until_msec && !memStillBlocking)
        {
            st.avoid_active = false;
            st.avoid_side = 0;
            st.has_push_start_ball = false;
        }
    }

    out.avoid_active = st.avoid_active;
    out.avoid_side = (st.avoid_side > 0) ? "left" : ((st.avoid_side < 0) ? "right" : "none");
    out.kick_dir_field = st.avoid_active
                             ? wrapPi(cfg.base_dir_rad + st.avoid_side * cfg.avoid_angle_rad)
                             : wrapPi(cfg.base_dir_rad);

    const double deltaDir = wrapPi(out.kick_dir_field - in.robot_ball_angle_field);
    const double dtMsec = hadLastTick ? (in.now_msec - prevTickMsec) : 1e9;
    const bool crossedZero = st.has_last_delta_dir &&
                             (deltaDir * st.last_delta_dir <= 0.0) &&
                             std::fabs(deltaDir) < M_PI / 6.0 &&
                             dtMsec >= 0.0 && dtMsec < 150.0;
    const bool aligned = (std::fabs(deltaDir) <= cfg.align_tolerance_rad) || crossedZero;
    st.last_delta_dir = deltaDir;
    st.has_last_delta_dir = true;

    if (!in.ball_known)
    {
        st.has_push_start_ball = false;
        st.has_push_start_time = false;
        out.decision = "find";
        return out;
    }

    // Emergency sidestep if an obstacle sits directly between the robot and the ball.
    bool emergencyBetween = false;
    double emergencyLateral = 0.0;
    double minEmergencyX = 1e9;
    for (const auto &p : activeObstacles)
    {
        if (p.x >= 0.18 && p.x <= cfg.emergency_sidestep_dist &&
            p.x < in.ball_range - 0.15 &&
            std::fabs(p.y) <= cfg.emergency_sidestep_half_width)
        {
            emergencyBetween = true;
            if (p.x < minEmergencyX)
            {
                minEmergencyX = p.x;
                emergencyLateral = p.y;
            }
        }
    }
    if (emergencyBetween)
    {
        st.has_push_start_ball = false;
        st.has_push_start_time = false;
        int side = st.avoid_side;
        if (side == 0)
        {
            if (std::fabs(emergencyLateral) > 0.05)
            {
                side = (emergencyLateral > 0.0) ? -1 : 1;
            }
            else
            {
                side = (cfg.preferred_side >= 0) ? 1 : -1;
            }
        }
        out.decision = (side > 0) ? "sidestep_left" : "sidestep_right";
        return out;
    }

    const double chaseThresh = cfg.chase_threshold * (in.last_decision == "chase" ? 0.88 : 1.0);
    if (in.ball_range > chaseThresh)
    {
        st.has_push_start_ball = false;
        st.has_push_start_time = false;
        out.decision = "chase";
        return out;
    }

    if (aligned && in.ball_detected && std::fabs(in.ball_yaw_robot) < M_PI / 3.0 && in.ball_range <= cfg.push_max_range)
    {
        if (st.avoid_active)
        {
            if (!st.has_push_start_ball)
            {
                st.push_start_ball_field = in.ball_field;
                st.has_push_start_ball = true;
            }
            if (!st.has_push_start_time)
            {
                st.push_start_msec = in.now_msec;
                st.has_push_start_time = true;
            }
            out.decision = "push_avoid";
        }
        else
        {
            st.has_push_start_ball = false;
            st.has_push_start_time = false;
            out.decision = "dribble";
        }
        return out;
    }

    st.has_push_start_ball = false;
    st.has_push_start_time = false;
    if (st.avoid_active && in.ball_range < cfg.backup_range && std::fabs(deltaDir) > cfg.align_tolerance_rad)
    {
        out.decision = "backup";
        return out;
    }

    out.decision = "adjust";
    return out;
}

enum class TurnWalkPhase
{
    kWalkForward = 0,
    kTurnToAvoid,
    kWalkAvoid,
    kTurnBack
};

struct TurnWalkAvoidConfig
{
    double base_dir_rad = 0.0;
    double avoid_angle_rad = 40.0 * M_PI / 180.0;
    double forward_vx = 0.30;
    double avoid_vx = 0.30;
    double turn_vtheta_limit = 0.50;
    double turn_kp = 1.5;
    double heading_tol_rad = 8.0 * M_PI / 180.0;
    double heading_realign_rad = 14.0 * M_PI / 180.0;
    double avoid_walk_dist = 1.1;
    double avoid_walk_msec = 3500.0;
    double turn_timeout_msec = 4000.0;
    double retrigger_cooldown_msec = 500.0;
};

struct TurnWalkAvoidInput
{
    bool frontal_blocked = false;
    int avoid_side = 0; // +1 = left, -1 = right, 0 = none
    Point2 robot_field;
    double robot_theta_field = 0.0;
    double now_msec = 0.0;
};

struct TurnWalkAvoidState
{
    TurnWalkPhase phase = TurnWalkPhase::kWalkForward;
    int latched_side = 0;
    double target_avoid_theta = 0.0;
    double phase_start_msec = 0.0;
    Point2 walk_start_pos;
    double cooldown_until_msec = 0.0;
    bool realign_active = false;
    bool has_last_tick = false;
    double last_tick_msec = 0.0;
};

struct TurnWalkAvoidOutput
{
    double vx = 0.0;
    double vtheta = 0.0;
    TurnWalkPhase phase = TurnWalkPhase::kWalkForward;
    std::string phase_name = "walk_forward";
    int latched_side = 0;
    std::string avoid_side = "none";
};

inline TurnWalkAvoidOutput evaluateTurnWalkAvoid(
    const TurnWalkAvoidConfig &cfg,
    const TurnWalkAvoidInput &in,
    TurnWalkAvoidState &st)
{
    if (st.has_last_tick &&
        (in.now_msec < st.last_tick_msec - 100.0 || (in.now_msec - st.last_tick_msec) > 500.0))
    {
        st = TurnWalkAvoidState{};
    }
    st.last_tick_msec = in.now_msec;
    st.has_last_tick = true;

    if (st.phase == TurnWalkPhase::kWalkForward &&
        in.frontal_blocked && in.avoid_side != 0 && in.now_msec >= st.cooldown_until_msec)
    {
        st.phase = TurnWalkPhase::kTurnToAvoid;
        st.latched_side = (in.avoid_side > 0) ? 1 : -1;
        st.target_avoid_theta = wrapPi(cfg.base_dir_rad + st.latched_side * std::fabs(cfg.avoid_angle_rad));
        st.phase_start_msec = in.now_msec;
        st.realign_active = false;
    }

    if (st.phase == TurnWalkPhase::kTurnToAvoid)
    {
        const double err = wrapPi(st.target_avoid_theta - in.robot_theta_field);
        const double elapsed = in.now_msec - st.phase_start_msec;
        if (std::fabs(err) <= cfg.heading_tol_rad || elapsed >= cfg.turn_timeout_msec)
        {
            st.phase = TurnWalkPhase::kWalkAvoid;
            st.phase_start_msec = in.now_msec;
            st.walk_start_pos = in.robot_field;
        }
        else
        {
            TurnWalkAvoidOutput out;
            out.vx = 0.0;
            out.vtheta = clampVal(cfg.turn_kp * err, -cfg.turn_vtheta_limit, cfg.turn_vtheta_limit);
            out.phase = st.phase;
            out.phase_name = "turn_to_avoid";
            out.latched_side = st.latched_side;
            out.avoid_side = (st.latched_side > 0) ? "left" : ((st.latched_side < 0) ? "right" : "none");
            return out;
        }
    }

    if (st.phase == TurnWalkPhase::kWalkAvoid)
    {
        const double walked = std::hypot(in.robot_field.x - st.walk_start_pos.x,
                                         in.robot_field.y - st.walk_start_pos.y);
        const double elapsed = in.now_msec - st.phase_start_msec;
        const bool distDone = (cfg.avoid_walk_dist > 0.0 && walked >= cfg.avoid_walk_dist);
        const bool timeDone = (cfg.avoid_walk_msec > 0.0 && elapsed >= cfg.avoid_walk_msec);
        if (distDone || timeDone)
        {
            st.phase = TurnWalkPhase::kTurnBack;
            st.phase_start_msec = in.now_msec;
        }
        else
        {
            TurnWalkAvoidOutput out;
            out.vx = cfg.avoid_vx;
            out.vtheta = 0.0;
            out.phase = st.phase;
            out.phase_name = "walk_avoid";
            out.latched_side = st.latched_side;
            out.avoid_side = (st.latched_side > 0) ? "left" : ((st.latched_side < 0) ? "right" : "none");
            return out;
        }
    }

    if (st.phase == TurnWalkPhase::kTurnBack)
    {
        const double err = wrapPi(cfg.base_dir_rad - in.robot_theta_field);
        const double elapsed = in.now_msec - st.phase_start_msec;
        if (std::fabs(err) <= cfg.heading_tol_rad || elapsed >= cfg.turn_timeout_msec)
        {
            st.phase = TurnWalkPhase::kWalkForward;
            st.cooldown_until_msec = in.now_msec + cfg.retrigger_cooldown_msec;
            st.latched_side = 0;
            st.realign_active = false;
        }
        else
        {
            TurnWalkAvoidOutput out;
            out.vx = 0.0;
            out.vtheta = clampVal(cfg.turn_kp * err, -cfg.turn_vtheta_limit, cfg.turn_vtheta_limit);
            out.phase = st.phase;
            out.phase_name = "turn_back";
            out.latched_side = st.latched_side;
            out.avoid_side = (st.latched_side > 0) ? "left" : ((st.latched_side < 0) ? "right" : "none");
            return out;
        }
    }

    // kWalkForward
    const double err = wrapPi(cfg.base_dir_rad - in.robot_theta_field);
    if (!st.realign_active && std::fabs(err) > cfg.heading_realign_rad)
    {
        st.realign_active = true;
    }
    else if (st.realign_active && std::fabs(err) <= cfg.heading_tol_rad)
    {
        st.realign_active = false;
    }

    TurnWalkAvoidOutput out;
    out.phase = TurnWalkPhase::kWalkForward;
    out.latched_side = 0;
    out.avoid_side = "none";
    if (st.realign_active)
    {
        out.vx = 0.0;
        out.vtheta = clampVal(cfg.turn_kp * err, -cfg.turn_vtheta_limit, cfg.turn_vtheta_limit);
        out.phase_name = "realign";
    }
    else
    {
        out.vx = cfg.forward_vx;
        out.vtheta = 0.0;
        out.phase_name = "walk_forward";
    }
    return out;
}

struct SingleAxisBallConfig
{
    std::string mode = "dribble";     // "chase" | "adjust" | "dribble" | "push_avoid" | "turn_back"
    std::string orbit_mode = "sidestep"; // "sidestep" | "turn_walk"

    double vx_limit = 0.45;
    double vy_limit = 0.30;
    double vtheta_limit = 0.55;
    double turn_kp = 1.5;

    double chase_dist = 0.40;
    double chase_safe_dist = 0.55;
    double chase_turn_enter_rad = 18.0 * M_PI / 180.0;
    double chase_turn_exit_rad = 8.0 * M_PI / 180.0;

    double orbit_range = 0.45;
    double orbit_range_tol_inner = 0.12;
    double orbit_range_tol_outer = 0.15;
    double orbit_pos_tol = 0.15;
    double adjust_turn_enter_rad = 15.0 * M_PI / 180.0;
    double adjust_turn_exit_rad = 8.0 * M_PI / 180.0;

    double push_turn_enter_rad = 14.0 * M_PI / 180.0;
    double push_turn_exit_rad = 7.0 * M_PI / 180.0;

    double base_dir_rad = 0.0;
    double heading_tol_rad = 8.0 * M_PI / 180.0;
};

struct SingleAxisBallInput
{
    bool ball_known = false;
    double ball_range = 0.0;
    double ball_yaw_robot = 0.0;
    Point2 ball_field;
    Point2 robot_field;
    double robot_theta_field = 0.0;
    double robot_ball_angle_field = 0.0;
    double kick_dir_field = 0.0;
    double now_msec = 0.0;
};

struct SingleAxisBallState
{
    std::string last_mode;
    bool turning_to_target = false;
    bool turning_to_ball = false;
    bool has_last_tick = false;
    double last_tick_msec = 0.0;
};

struct SingleAxisBallOutput
{
    double vx = 0.0;
    double vy = 0.0;
    double vtheta = 0.0;
    std::string sub_action = "stop";
};

inline SingleAxisBallOutput evaluateSingleAxisBallMove(
    const SingleAxisBallConfig &cfg,
    const SingleAxisBallInput &in,
    SingleAxisBallState &st)
{
    if (st.has_last_tick &&
        (in.now_msec < st.last_tick_msec - 100.0 ||
         (in.now_msec - st.last_tick_msec) > 500.0 ||
         cfg.mode != st.last_mode))
    {
        st = SingleAxisBallState{};
    }
    st.last_mode = cfg.mode;
    st.last_tick_msec = in.now_msec;
    st.has_last_tick = true;

    SingleAxisBallOutput out;

    if (cfg.mode == "turn_back")
    {
        const double err = wrapPi(cfg.base_dir_rad - in.robot_theta_field);
        if (std::fabs(err) <= cfg.heading_tol_rad)
        {
            out.sub_action = "hold";
            return out;
        }
        out.vtheta = clampVal(cfg.turn_kp * err, -cfg.vtheta_limit, cfg.vtheta_limit);
        out.sub_action = "turn_back";
        return out;
    }

    if (!in.ball_known)
    {
        out.sub_action = "stop";
        return out;
    }

    if (cfg.mode == "dribble" || cfg.mode == "push_avoid")
    {
        const double err = wrapPi(in.ball_yaw_robot);
        if (!st.turning_to_ball && std::fabs(err) > cfg.push_turn_enter_rad)
        {
            st.turning_to_ball = true;
        }
        else if (st.turning_to_ball && std::fabs(err) <= cfg.push_turn_exit_rad)
        {
            st.turning_to_ball = false;
        }

        if (st.turning_to_ball)
        {
            out.vtheta = clampVal(cfg.turn_kp * err, -cfg.vtheta_limit, cfg.vtheta_limit);
            out.sub_action = "turn_to_ball";
        }
        else
        {
            out.vx = cfg.vx_limit;
            out.sub_action = "walk_straight";
        }
        return out;
    }

    if (cfg.mode == "chase")
    {
        const double theta_rb = in.robot_ball_angle_field;
        const double theta_br = std::atan2(in.robot_field.y - in.ball_field.y,
                                           in.robot_field.x - in.ball_field.x);
        Point2 target_f;
        if (std::fabs(wrapPi(in.kick_dir_field - theta_rb)) < M_PI / 2.0)
        {
            target_f.x = in.ball_field.x - cfg.chase_dist * std::cos(in.kick_dir_field);
            target_f.y = in.ball_field.y - cfg.chase_dist * std::sin(in.kick_dir_field);
        }
        else
        {
            const double cbSide = (wrapPi(theta_br - in.kick_dir_field) >= 0.0) ? 1.0 : -1.0;
            const double ratio = std::min(1.0, cfg.chase_safe_dist / std::max(in.ball_range, 1e-5));
            const double tanTheta = theta_br + cbSide * std::acos(ratio);
            target_f.x = in.ball_field.x + cfg.chase_safe_dist * std::cos(tanTheta);
            target_f.y = in.ball_field.y + cfg.chase_safe_dist * std::sin(tanTheta);
        }

        const double dx = target_f.x - in.robot_field.x;
        const double dy = target_f.y - in.robot_field.y;
        const double dist = std::hypot(dx, dy);
        const double err = wrapPi(std::atan2(dy, dx) - in.robot_theta_field);

        if (!st.turning_to_target && std::fabs(err) > cfg.chase_turn_enter_rad)
        {
            st.turning_to_target = true;
        }
        else if (st.turning_to_target && std::fabs(err) <= cfg.chase_turn_exit_rad)
        {
            st.turning_to_target = false;
        }

        if (st.turning_to_target)
        {
            out.vtheta = clampVal(cfg.turn_kp * err, -cfg.vtheta_limit, cfg.vtheta_limit);
            out.sub_action = "turn_to_target";
        }
        else
        {
            out.vx = std::min(cfg.vx_limit, std::max(0.20, dist));
            out.sub_action = "walk_to_target";
        }
        return out;
    }

    // cfg.mode == "adjust"
    if (cfg.orbit_mode == "turn_walk")
    {
        const Point2 target_f{
            in.ball_field.x - cfg.orbit_range * std::cos(in.kick_dir_field),
            in.ball_field.y - cfg.orbit_range * std::sin(in.kick_dir_field)};
        const double dx = target_f.x - in.robot_field.x;
        const double dy = target_f.y - in.robot_field.y;
        const double dist = std::hypot(dx, dy);
        if (dist > cfg.orbit_pos_tol)
        {
            const double err = wrapPi(std::atan2(dy, dx) - in.robot_theta_field);
            if (!st.turning_to_target && std::fabs(err) > cfg.chase_turn_enter_rad)
            {
                st.turning_to_target = true;
            }
            else if (st.turning_to_target && std::fabs(err) <= cfg.chase_turn_exit_rad)
            {
                st.turning_to_target = false;
            }

            if (st.turning_to_target)
            {
                out.vtheta = clampVal(cfg.turn_kp * err, -cfg.vtheta_limit, cfg.vtheta_limit);
                out.sub_action = "turn_to_orbit";
            }
            else
            {
                out.vx = std::min(cfg.vx_limit, std::max(0.15, dist));
                out.sub_action = "walk_to_orbit";
            }
            return out;
        }

        const double err = wrapPi(in.kick_dir_field - in.robot_theta_field);
        if (std::fabs(err) <= cfg.heading_tol_rad)
        {
            out.sub_action = "hold";
            return out;
        }
        out.vtheta = clampVal(cfg.turn_kp * err, -cfg.vtheta_limit, cfg.vtheta_limit);
        out.sub_action = "turn_to_kick_dir";
        return out;
    }

    // "sidestep" orbit mode: strict single-axis (turn -> range vx -> lateral vy)
    const double yawErr = wrapPi(in.ball_yaw_robot);
    if (!st.turning_to_ball && std::fabs(yawErr) > cfg.adjust_turn_enter_rad)
    {
        st.turning_to_ball = true;
    }
    else if (st.turning_to_ball && std::fabs(yawErr) <= cfg.adjust_turn_exit_rad)
    {
        st.turning_to_ball = false;
    }
    if (st.turning_to_ball)
    {
        out.vtheta = clampVal(cfg.turn_kp * yawErr, -cfg.vtheta_limit, cfg.vtheta_limit);
        out.sub_action = "turn_to_ball";
        return out;
    }

    if (in.ball_range > cfg.orbit_range + cfg.orbit_range_tol_outer)
    {
        out.vx = std::min(cfg.vx_limit, std::max(0.12, in.ball_range - cfg.orbit_range));
        out.sub_action = "step_forward";
        return out;
    }
    if (in.ball_range < cfg.orbit_range - cfg.orbit_range_tol_inner)
    {
        out.vx = -std::min(cfg.vx_limit, std::max(0.12, cfg.orbit_range - in.ball_range));
        out.sub_action = "step_backward";
        return out;
    }

    const double deltaDir = wrapPi(in.kick_dir_field - in.robot_ball_angle_field);
    const double orbitSign = (deltaDir > 0.0) ? -1.0 : 1.0;
    out.vy = orbitSign * cfg.vy_limit;
    out.sub_action = (orbitSign > 0.0) ? "sidestep_left" : "sidestep_right";
    return out;
}

} // namespace dribble_avoid
