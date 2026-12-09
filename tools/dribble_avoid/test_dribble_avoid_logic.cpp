#include "dribble_avoid_logic.h"

#include <cassert>
#include <cmath>
#include <iostream>
#include <string>

using namespace dribble_avoid;

namespace
{

constexpr double kDegToRad = M_PI / 180.0;

bool near(double a, double b, double eps = 1e-6)
{
    return std::fabs(a - b) <= eps;
}

Input makeBaseInput(double nowMsec, Point2 robotField, double robotTheta, Point2 ballField, bool ballDetected = true)
{
    Input in;
    in.ball_known = true;
    in.ball_detected = ballDetected;
    in.robot_field = robotField;
    in.robot_theta_field = robotTheta;
    in.ball_field = ballField;

    const double dx = ballField.x - robotField.x;
    const double dy = ballField.y - robotField.y;
    const double cosR = std::cos(robotTheta);
    const double sinR = std::sin(robotTheta);
    in.ball_robot = {dx * cosR + dy * sinR, -dx * sinR + dy * cosR};
    in.ball_range = std::hypot(dx, dy);
    in.ball_yaw_robot = std::atan2(in.ball_robot.y, in.ball_robot.x);
    in.robot_ball_angle_field = std::atan2(dy, dx);
    in.now_msec = nowMsec;
    return in;
}

void testBallUnknownFindsBall()
{
    Config cfg;
    State st;
    Input in;
    in.ball_known = false;
    in.now_msec = 100.0;
    auto out = evaluate(cfg, in, st);
    assert(out.decision == "find");
    assert(!out.avoid_active);
}

void testClearPathChaseAdjustDribble()
{
    Config cfg;
    State st;

    // Far ball -> chase
    auto in1 = makeBaseInput(100.0, {0.0, 0.0}, 0.0, {1.2, 0.0});
    auto out1 = evaluate(cfg, in1, st);
    assert(out1.decision == "chase");
    assert(near(out1.kick_dir_field, 0.0));

    // Close ball but misaligned -> adjust
    auto in2 = makeBaseInput(200.0, {0.8, -0.3}, 0.5, {1.2, 0.0});
    in2.last_decision = out1.decision;
    auto out2 = evaluate(cfg, in2, st);
    assert(out2.decision == "adjust");
    assert(near(out2.kick_dir_field, 0.0));

    // Behind ball aligned -> dribble
    auto in3 = makeBaseInput(300.0, {0.8, 0.0}, 0.0, {1.2, 0.0});
    in3.last_decision = out2.decision;
    auto out3 = evaluate(cfg, in3, st);
    assert(out3.decision == "dribble");
    assert(!out3.avoid_active);
    assert(near(out3.kick_dir_field, 0.0));
}

void testObstacleSourceVisionOnly()
{
    Config cfg;
    cfg.obstacle_source = "vision";
    cfg.vision_min_confidence = 35.0;

    // Depth obstacle should be ignored in vision mode
    {
        State st;
        auto in = makeBaseInput(100.0, {0.0, 0.0}, 0.0, {0.4, 0.0});
        in.depth_obstacles.push_back({{1.2, 0.0}, 15.0});
        auto out = evaluate(cfg, in, st);
        assert(!out.frontal_blocked);
        assert(!out.avoid_active);
        assert(out.decision == "dribble");
    }

    // Low-confidence vision detection should be ignored
    {
        State st;
        auto in = makeBaseInput(100.0, {0.0, 0.0}, 0.0, {0.4, 0.0});
        in.vision_obstacles.push_back({{1.2, 0.0}, 30.0});
        auto out = evaluate(cfg, in, st);
        assert(!out.frontal_blocked);
        assert(out.decision == "dribble");
    }

    // Valid vision detection triggers avoidance
    {
        State st;
        auto in = makeBaseInput(100.0, {0.0, 0.0}, 0.0, {0.4, 0.0});
        in.vision_obstacles.push_back({{1.2, 0.0}, 60.0});
        auto out = evaluate(cfg, in, st);
        assert(out.frontal_blocked);
        assert(out.avoid_active);
        assert(out.decision == "adjust");
    }
}

void testObstacleSourceDepthOnlyAndBallExclusion()
{
    Config cfg;
    cfg.obstacle_source = "depth";
    cfg.depth_min_points = 5.0;
    cfg.ball_exclude_radius = 0.25;

    // Vision obstacle should be ignored in depth mode
    {
        State st;
        auto in = makeBaseInput(100.0, {0.0, 0.0}, 0.0, {0.4, 0.0});
        in.vision_obstacles.push_back({{1.2, 0.0}, 95.0});
        auto out = evaluate(cfg, in, st);
        assert(!out.frontal_blocked);
        assert(out.decision == "dribble");
    }

    // Depth points on the ball itself should be excluded
    {
        State st;
        auto in = makeBaseInput(100.0, {0.0, 0.0}, 0.0, {0.45, 0.0});
        in.depth_obstacles.push_back({{0.48, 0.02}, 25.0});
        auto out = evaluate(cfg, in, st);
        assert(!out.frontal_blocked);
        assert(out.active_obstacle_count == 0);
        assert(out.decision == "dribble");
    }

    // Depth cell below min points should be ignored; >= min points should block
    {
        State st;
        auto in = makeBaseInput(100.0, {0.0, 0.0}, 0.0, {0.45, 0.0});
        in.depth_obstacles.push_back({{1.3, 0.0}, 4.0});
        auto outLow = evaluate(cfg, in, st);
        assert(!outLow.frontal_blocked);

        in.depth_obstacles.push_back({{1.3, 0.0}, 8.0});
        auto outHigh = evaluate(cfg, in, st);
        assert(outHigh.frontal_blocked);
        assert(outHigh.avoid_active);
    }
}

void testObstacleSourceBoth()
{
    Config cfg;
    cfg.obstacle_source = "both";

    {
        State st;
        auto in = makeBaseInput(100.0, {0.0, 0.0}, 0.0, {0.45, 0.0});
        in.vision_obstacles.push_back({{1.4, 0.0}, 70.0});
        auto out = evaluate(cfg, in, st);
        assert(out.frontal_blocked);
        assert(out.avoid_active);
    }

    {
        State st;
        auto in = makeBaseInput(100.0, {0.0, 0.0}, 0.0, {0.45, 0.0});
        in.depth_obstacles.push_back({{1.4, 0.0}, 10.0});
        auto out = evaluate(cfg, in, st);
        assert(out.frontal_blocked);
        assert(out.avoid_active);
    }
}

void testSideSelectionByObstacleOffsetAndPreference()
{
    // Obstacle biased to the left -> push right (-40 deg)
    {
        Config cfg;
        State st;
        auto in = makeBaseInput(100.0, {0.0, 0.0}, 0.0, {0.45, 0.0});
        in.vision_obstacles.push_back({{1.3, 0.20}, 80.0});
        auto out = evaluate(cfg, in, st);
        assert(out.avoid_active);
        assert(out.avoid_side == "right");
        assert(near(out.kick_dir_field, -40.0 * kDegToRad));
    }

    // Obstacle biased to the right -> push left (+40 deg)
    {
        Config cfg;
        State st;
        auto in = makeBaseInput(100.0, {0.0, 0.0}, 0.0, {0.45, 0.0});
        in.vision_obstacles.push_back({{1.3, -0.20}, 80.0});
        auto out = evaluate(cfg, in, st);
        assert(out.avoid_active);
        assert(out.avoid_side == "left");
        assert(near(out.kick_dir_field, 40.0 * kDegToRad));
    }

    // Dead-center obstacle respects preferred_side
    {
        Config cfg;
        cfg.preferred_side = -1;
        State st;
        auto in = makeBaseInput(100.0, {0.0, 0.0}, 0.0, {0.45, 0.0});
        in.vision_obstacles.push_back({{1.3, 0.0}, 80.0});
        auto out = evaluate(cfg, in, st);
        assert(out.avoid_active);
        assert(out.avoid_side == "right");
        assert(near(out.kick_dir_field, -40.0 * kDegToRad));
    }
}

void testHysteresisLatchWhenObstacleLeavesFov()
{
    Config cfg;
    cfg.avoid_hold_msec = 2500.0;
    State st;

    // Frame 1: obstacle detected on left, robot enters avoidance to the right
    auto in1 = makeBaseInput(1000.0, {0.0, 0.0}, 0.0, {0.45, 0.0});
    in1.vision_obstacles.push_back({{1.3, 0.15}, 85.0});
    auto out1 = evaluate(cfg, in1, st);
    assert(out1.avoid_active);
    assert(out1.avoid_side == "right");

    // Frame 2: robot adjusts around ball and obstacle leaves FOV (no detections)
    auto in2 = makeBaseInput(1500.0, {0.2, 0.3}, -0.3, {0.45, 0.0});
    in2.last_decision = out1.decision;
    auto out2 = evaluate(cfg, in2, st);
    assert(out2.avoid_active);
    assert(out2.avoid_side == "right");
    assert(near(out2.kick_dir_field, -40.0 * kDegToRad));
}

void testFullDribbleAvoidResumeSequence()
{
    Config cfg;
    State st;

    // 1. Dribbling forward cleanly
    auto in1 = makeBaseInput(100.0, {0.0, 0.0}, 0.0, {0.42, 0.0});
    auto out1 = evaluate(cfg, in1, st);
    assert(out1.decision == "dribble");
    assert(!out1.avoid_active);
    assert(near(out1.kick_dir_field, 0.0));

    // 2. Human defender steps in front slightly to the right -> choose left diagonal push
    auto in2 = makeBaseInput(200.0, {0.5, 0.0}, 0.0, {0.92, 0.0});
    in2.last_decision = out1.decision;
    in2.vision_obstacles.push_back({{1.2, -0.15}, 85.0});
    auto out2 = evaluate(cfg, in2, st);
    assert(out2.avoid_active);
    assert(out2.avoid_side == "left");
    assert(near(out2.kick_dir_field, 40.0 * kDegToRad));
    assert(out2.decision == "adjust");

    // 3. Robot orbits behind ball aligned with +40 deg -> push_avoid
    const double thetaAlign = 40.0 * kDegToRad;
    Point2 ball2{0.92, 0.0};
    Point2 robotAligned{ball2.x - 0.42 * std::cos(thetaAlign), ball2.y - 0.42 * std::sin(thetaAlign)};
    auto in3 = makeBaseInput(900.0, robotAligned, thetaAlign, ball2);
    in3.last_decision = out2.decision;
    auto out3 = evaluate(cfg, in3, st);
    assert(out3.avoid_active);
    assert(out3.decision == "push_avoid");
    assert(near(out3.kick_dir_field, thetaAlign));

    // 4. Diagonal push moves the ball diagonally past/clear of the human obstacle
    Point2 ballAfterPush{ball2.x + 0.80 * std::cos(thetaAlign), ball2.y + 0.80 * std::sin(thetaAlign)};
    Point2 robotDuringPush{robotAligned.x + 0.25 * std::cos(thetaAlign), robotAligned.y + 0.25 * std::sin(thetaAlign)};
    auto in4 = makeBaseInput(1400.0, robotDuringPush, thetaAlign, ballAfterPush);
    in4.last_decision = out3.decision;
    auto out4 = evaluate(cfg, in4, st);
    assert(!out4.avoid_active);
    assert(near(out4.kick_dir_field, 0.0));
    assert(out4.decision == "chase");

    // 5. Robot chases behind the pushed ball and resumes forward dribble
    Point2 robotBehindBall{ballAfterPush.x - 0.42, ballAfterPush.y};
    auto in5 = makeBaseInput(2200.0, robotBehindBall, 0.0, ballAfterPush);
    in5.last_decision = out4.decision;
    auto out5 = evaluate(cfg, in5, st);
    assert(!out5.avoid_active);
    assert(near(out5.kick_dir_field, 0.0));
    assert(out5.decision == "dribble");
}

void testBackupWhenTooCloseAndMisaligned()
{
    Config cfg;
    cfg.backup_range = 0.28;
    State st;

    auto in = makeBaseInput(100.0, {0.0, 0.0}, 0.0, {0.22, 0.0});
    in.vision_obstacles.push_back({{1.1, 0.0}, 80.0});
    auto out = evaluate(cfg, in, st);
    assert(out.avoid_active);
    assert(out.decision == "backup");
}

void testEmergencySidestepWhenObstacleBetweenRobotAndBall()
{
    Config cfg;
    State st;

    auto in = makeBaseInput(100.0, {0.0, 0.0}, 0.0, {0.80, 0.0});
    in.depth_obstacles.push_back({{0.35, 0.10}, 12.0});
    auto out = evaluate(cfg, in, st);
    assert(out.decision == "sidestep_right");

    State st2;
    auto inLeft = makeBaseInput(100.0, {0.0, 0.0}, 0.0, {0.80, 0.0});
    inLeft.depth_obstacles.push_back({{0.35, -0.10}, 12.0});
    auto outLeft = evaluate(cfg, inLeft, st2);
    assert(outLeft.decision == "sidestep_left");
}

void testNonZeroBaseDirAndClockRollback()
{
    Config cfg;
    cfg.base_dir_rad = 30.0 * kDegToRad;
    cfg.avoid_angle_rad = 40.0 * kDegToRad;
    State st;

    // Robot facing 30 deg, obstacle straight ahead in base_dir (+30 deg field = 0 deg robot)
    auto in1 = makeBaseInput(5000.0, {0.0, 0.0}, 30.0 * kDegToRad, {0.42 * std::cos(30.0 * kDegToRad), 0.42 * std::sin(30.0 * kDegToRad)});
    in1.vision_obstacles.push_back({{1.1, -0.12}, 90.0});
    auto out1 = evaluate(cfg, in1, st);
    assert(out1.avoid_active);
    assert(out1.avoid_side == "left");
    assert(near(out1.kick_dir_field, 70.0 * kDegToRad));

    // Clock rollback resets latched avoidance state cleanly
    auto inRollback = makeBaseInput(100.0, {0.0, 0.0}, 30.0 * kDegToRad, {0.42 * std::cos(30.0 * kDegToRad), 0.42 * std::sin(30.0 * kDegToRad)});
    auto outRollback = evaluate(cfg, inRollback, st);
    assert(!outRollback.avoid_active);
    assert(near(outRollback.kick_dir_field, 30.0 * kDegToRad));
    assert(outRollback.decision == "dribble");
}

void assertSingleAxis(double vx, double vy, double vtheta)
{
    int nonZero = 0;
    if (std::fabs(vx) > 1e-9) ++nonZero;
    if (std::fabs(vy) > 1e-9) ++nonZero;
    if (std::fabs(vtheta) > 1e-9) ++nonZero;
    assert(nonZero <= 1);
}

void testTurnWalkAvoidFullSequence()
{
    TurnWalkAvoidConfig cfg;
    TurnWalkAvoidState st;

    // 1. Clear path -> walk_forward (0.30, 0, 0)
    TurnWalkAvoidInput in1{false, 0, {0.0, 0.0}, 0.0, 100.0};
    auto out1 = evaluateTurnWalkAvoid(cfg, in1, st);
    assert(out1.phase_name == "walk_forward");
    assert(near(out1.vx, 0.30));
    assert(near(out1.vtheta, 0.0));

    // 2. Frontal blocked on left -> turn_to_avoid right (-40 deg)
    TurnWalkAvoidInput in2{true, -1, {0.3, 0.0}, 0.0, 150.0};
    auto out2 = evaluateTurnWalkAvoid(cfg, in2, st);
    assert(out2.phase_name == "turn_to_avoid");
    assert(out2.avoid_side == "right");
    assert(near(out2.vx, 0.0));
    assert(out2.vtheta < 0.0);

    // 3. Reached -40 deg -> walk_avoid straight (0.30, 0, 0)
    const double targetTheta = -40.0 * kDegToRad;
    TurnWalkAvoidInput in3{false, 0, {0.3, 0.0}, targetTheta, 200.0};
    auto out3 = evaluateTurnWalkAvoid(cfg, in3, st);
    assert(out3.phase_name == "walk_avoid");
    assert(out3.avoid_side == "right");
    assert(near(out3.vx, 0.30));
    assert(near(out3.vtheta, 0.0));

    // 4. Walked 1.15 m along -40 deg -> turn_back to 0 deg
    TurnWalkAvoidInput in4{
        false, 0,
        {0.3 + 1.15 * std::cos(targetTheta), 1.15 * std::sin(targetTheta)},
        targetTheta, 250.0};
    auto out4 = evaluateTurnWalkAvoid(cfg, in4, st);
    assert(out4.phase_name == "turn_back");
    assert(out4.avoid_side == "right");
    assert(near(out4.vx, 0.0));
    assert(out4.vtheta > 0.0);

    // 5. Returned to 0 deg -> back to walk_forward, and cooldown blocks immediate retrigger
    TurnWalkAvoidInput in5{
        true, -1,
        {0.3 + 1.15 * std::cos(targetTheta), 1.15 * std::sin(targetTheta)},
        0.0, 300.0};
    auto out5 = evaluateTurnWalkAvoid(cfg, in5, st);
    assert(out5.phase_name == "walk_forward");
    assert(out5.avoid_side == "none");
    assert(near(out5.vx, 0.30));
    assert(near(out5.vtheta, 0.0));

    // 6. After cooldown expires (300 + 500 = 800 ms), blocked obstacle retriggers
    TurnWalkAvoidInput in6{
        true, -1,
        {0.5 + 1.15 * std::cos(targetTheta), 1.15 * std::sin(targetTheta)},
        0.0, 850.0};
    auto out6 = evaluateTurnWalkAvoid(cfg, in6, st);
    assert(out6.phase_name == "turn_to_avoid");
}

void testTurnWalkAvoidTimeoutsRealignAndResets()
{
    TurnWalkAvoidConfig cfg;
    cfg.avoid_walk_dist = 5.0; // force time-based finish
    cfg.avoid_walk_msec = 500.0;
    cfg.turn_timeout_msec = 400.0;
    TurnWalkAvoidState st;

    // Realign hysteresis: >14 deg triggers realign, stays realign at 10 deg, exits at <=8 deg
    auto r1 = evaluateTurnWalkAvoid(cfg, {false, 0, {0, 0}, 16.0 * kDegToRad, 100.0}, st);
    assert(r1.phase_name == "realign");
    assert(near(r1.vx, 0.0));
    assert(r1.vtheta < 0.0);

    auto r2 = evaluateTurnWalkAvoid(cfg, {false, 0, {0, 0}, 10.0 * kDegToRad, 150.0}, st);
    assert(r2.phase_name == "realign");

    auto r3 = evaluateTurnWalkAvoid(cfg, {false, 0, {0, 0}, 5.0 * kDegToRad, 200.0}, st);
    assert(r3.phase_name == "walk_forward");
    assert(near(r3.vx, 0.30));

    // Trigger avoidance then hit turn_timeout_msec -> walk_avoid -> avoid_walk_msec -> turn_back -> turn_timeout_msec
    auto t1 = evaluateTurnWalkAvoid(cfg, {true, 1, {0, 0}, 0.0, 250.0}, st);
    assert(t1.phase_name == "turn_to_avoid");
    auto t2 = evaluateTurnWalkAvoid(cfg, {true, 1, {0, 0}, 0.0, 700.0}, st); // +450ms >= 400ms (still < 500ms tick gap)
    assert(t2.phase_name == "walk_avoid");
    auto t3 = evaluateTurnWalkAvoid(cfg, {false, 0, {0, 0}, 40.0 * kDegToRad, 1100.0}, st);
    assert(t3.phase_name == "walk_avoid");
    auto t4 = evaluateTurnWalkAvoid(cfg, {false, 0, {0, 0}, 40.0 * kDegToRad, 1250.0}, st); // +550ms >= 500ms walk timeout
    assert(t4.phase_name == "turn_back");
    auto t5 = evaluateTurnWalkAvoid(cfg, {false, 0, {0, 0}, 30.0 * kDegToRad, 1700.0}, st); // +450ms >= 400ms turn timeout
    assert(t5.phase_name == "realign" || t5.phase_name == "walk_forward");

    // Pause > 500 ms resets state cleanly to walk_forward
    evaluateTurnWalkAvoid(cfg, {true, 1, {0, 0}, 0.0, 2600.0}, st); // after cooldown + pause reset
    assert(st.phase == TurnWalkPhase::kTurnToAvoid);
    auto afterPause = evaluateTurnWalkAvoid(cfg, {false, 0, {0, 0}, 0.0, 3200.0}, st); // +600ms > 500ms
    assert(afterPause.phase_name == "walk_forward");

    // Clock rollback resets state cleanly
    evaluateTurnWalkAvoid(cfg, {true, -1, {0, 0}, 0.0, 3250.0}, st);
    assert(st.phase == TurnWalkPhase::kTurnToAvoid);
    auto afterRollback = evaluateTurnWalkAvoid(cfg, {false, 0, {0, 0}, 0.0, 100.0}, st);
    assert(afterRollback.phase_name == "walk_forward");
}

void testSingleAxisBallMoveModesAndInvariant()
{
    // 1. turn_back mode
    {
        SingleAxisBallConfig cfg;
        cfg.mode = "turn_back";
        cfg.base_dir_rad = 0.0;
        SingleAxisBallState st;
        SingleAxisBallInput in;
        in.robot_theta_field = 35.0 * kDegToRad;
        in.now_msec = 100.0;
        auto o1 = evaluateSingleAxisBallMove(cfg, in, st);
        assertSingleAxis(o1.vx, o1.vy, o1.vtheta);
        assert(o1.sub_action == "turn_back" && o1.vtheta < 0.0);

        in.robot_theta_field = 3.0 * kDegToRad;
        in.now_msec = 150.0;
        auto o2 = evaluateSingleAxisBallMove(cfg, in, st);
        assertSingleAxis(o2.vx, o2.vy, o2.vtheta);
        assert(o2.sub_action == "hold" && near(o2.vtheta, 0.0));
    }

    // 2. dribble & push_avoid modes
    for (const char *mode : {"dribble", "push_avoid"})
    {
        SingleAxisBallConfig cfg;
        cfg.mode = mode;
        cfg.vx_limit = 0.45;
        SingleAxisBallState st;
        SingleAxisBallInput in;
        in.ball_known = true;
        in.ball_range = 0.5;
        in.ball_yaw_robot = 20.0 * kDegToRad;
        in.now_msec = 100.0;
        auto o1 = evaluateSingleAxisBallMove(cfg, in, st);
        assertSingleAxis(o1.vx, o1.vy, o1.vtheta);
        assert(o1.sub_action == "turn_to_ball" && o1.vtheta > 0.0);

        in.ball_yaw_robot = 4.0 * kDegToRad;
        in.now_msec = 150.0;
        auto o2 = evaluateSingleAxisBallMove(cfg, in, st);
        assertSingleAxis(o2.vx, o2.vy, o2.vtheta);
        assert(o2.sub_action == "walk_straight" && near(o2.vx, 0.45));
    }

    // 3. chase mode
    {
        SingleAxisBallConfig cfg;
        cfg.mode = "chase";
        SingleAxisBallState st;
        SingleAxisBallInput in;
        in.ball_known = true;
        in.ball_field = {2.0, 0.0};
        in.robot_field = {0.0, 0.0};
        in.robot_theta_field = 45.0 * kDegToRad;
        in.robot_ball_angle_field = 0.0;
        in.kick_dir_field = 0.0;
        in.ball_range = 2.0;
        in.now_msec = 100.0;
        auto o1 = evaluateSingleAxisBallMove(cfg, in, st);
        assertSingleAxis(o1.vx, o1.vy, o1.vtheta);
        assert(o1.sub_action == "turn_to_target" && o1.vtheta < 0.0);

        in.robot_theta_field = 2.0 * kDegToRad;
        in.now_msec = 150.0;
        auto o2 = evaluateSingleAxisBallMove(cfg, in, st);
        assertSingleAxis(o2.vx, o2.vy, o2.vtheta);
        assert(o2.sub_action == "walk_to_target" && o2.vx > 0.0);
    }

    // 4. adjust mode (sidestep orbit)
    {
        SingleAxisBallConfig cfg;
        cfg.mode = "adjust";
        cfg.orbit_mode = "sidestep";
        cfg.orbit_range = 0.45;
        SingleAxisBallState st;
        SingleAxisBallInput in;
        in.ball_known = true;
        in.kick_dir_field = 40.0 * kDegToRad;
        in.robot_ball_angle_field = 0.0;
        in.now_msec = 100.0;

        // Misaligned yaw -> pure turn
        in.ball_yaw_robot = -25.0 * kDegToRad;
        in.ball_range = 0.45;
        auto o1 = evaluateSingleAxisBallMove(cfg, in, st);
        assertSingleAxis(o1.vx, o1.vy, o1.vtheta);
        assert(o1.sub_action == "turn_to_ball" && o1.vtheta < 0.0);

        // Far range -> pure forward vx
        in.ball_yaw_robot = 0.0;
        in.ball_range = 0.70;
        in.now_msec = 150.0;
        auto o2 = evaluateSingleAxisBallMove(cfg, in, st);
        assertSingleAxis(o2.vx, o2.vy, o2.vtheta);
        assert(o2.sub_action == "step_forward" && o2.vx > 0.0);

        // Too close -> pure backward vx
        in.ball_range = 0.25;
        in.now_msec = 200.0;
        auto o3 = evaluateSingleAxisBallMove(cfg, in, st);
        assertSingleAxis(o3.vx, o3.vy, o3.vtheta);
        assert(o3.sub_action == "step_backward" && o3.vx < 0.0);

        // Good range & yaw -> pure sidestep right (deltaDir > 0 => orbitSign = -1)
        in.ball_range = 0.45;
        in.now_msec = 250.0;
        auto o4 = evaluateSingleAxisBallMove(cfg, in, st);
        assertSingleAxis(o4.vx, o4.vy, o4.vtheta);
        assert(o4.sub_action == "sidestep_right" && o4.vy < 0.0);
    }

    // 5. adjust mode (turn_walk orbit)
    {
        SingleAxisBallConfig cfg;
        cfg.mode = "adjust";
        cfg.orbit_mode = "turn_walk";
        cfg.orbit_range = 0.45;
        cfg.orbit_pos_tol = 0.15;
        SingleAxisBallState st;
        SingleAxisBallInput in;
        in.ball_known = true;
        in.kick_dir_field = 40.0 * kDegToRad;
        in.ball_field = {1.0, 0.0};
        in.robot_field = {0.45, 0.0};
        in.robot_theta_field = 0.0;
        in.now_msec = 100.0;

        // Orbit point is (1 - 0.45*cos40, -0.45*sin40) = (0.655, -0.289), angle ~ -54.7 deg
        auto o1 = evaluateSingleAxisBallMove(cfg, in, st);
        assertSingleAxis(o1.vx, o1.vy, o1.vtheta);
        assert(o1.sub_action == "turn_to_orbit" && near(o1.vy, 0.0));

        in.robot_theta_field = -54.7 * kDegToRad;
        in.now_msec = 150.0;
        auto o2 = evaluateSingleAxisBallMove(cfg, in, st);
        assertSingleAxis(o2.vx, o2.vy, o2.vtheta);
        assert(o2.sub_action == "walk_to_orbit" && o2.vx > 0.0 && near(o2.vy, 0.0));

        // Arrived at orbit point -> turn_to_kick_dir (+40 deg)
        in.robot_field = {1.0 - 0.45 * std::cos(40.0 * kDegToRad), -0.45 * std::sin(40.0 * kDegToRad)};
        in.robot_theta_field = -50.0 * kDegToRad;
        in.now_msec = 200.0;
        auto o3 = evaluateSingleAxisBallMove(cfg, in, st);
        assertSingleAxis(o3.vx, o3.vy, o3.vtheta);
        assert(o3.sub_action == "turn_to_kick_dir" && o3.vtheta > 0.0 && near(o3.vy, 0.0));

        in.robot_theta_field = 40.0 * kDegToRad;
        in.now_msec = 250.0;
        auto o4 = evaluateSingleAxisBallMove(cfg, in, st);
        assertSingleAxis(o4.vx, o4.vy, o4.vtheta);
        assert(o4.sub_action == "hold");
    }
}

void testDribbleAvoidReturnHeadingSequence()
{
    Config cfg;
    cfg.enable_return_heading = true;
    cfg.return_heading_tol_rad = 10.0 * kDegToRad;
    cfg.push_max_msec = 1500.0;
    State st;

    const double thetaAlign = 40.0 * kDegToRad;
    Point2 ball1{0.92, 0.0};
    // 1. Detect obstacle -> avoid left (+40 deg)
    auto in1 = makeBaseInput(100.0, {0.5, 0.0}, 0.0, ball1);
    in1.vision_obstacles.push_back({{1.2, -0.15}, 85.0});
    auto out1 = evaluate(cfg, in1, st);
    assert(out1.avoid_active && out1.avoid_side == "left");

    // 2. Orbit behind ball aligned with +40 deg -> push_avoid
    Point2 robotAligned{ball1.x - 0.42 * std::cos(thetaAlign), ball1.y - 0.42 * std::sin(thetaAlign)};
    auto in2 = makeBaseInput(500.0, robotAligned, thetaAlign, ball1);
    in2.last_decision = out1.decision;
    auto out2 = evaluate(cfg, in2, st);
    assert(out2.decision == "push_avoid");

    // 3. Push moves ball past obstacle -> enters turn_back (instead of clearing immediately)
    Point2 ballAfter{ball1.x + 0.80 * std::cos(thetaAlign), ball1.y + 0.80 * std::sin(thetaAlign)};
    Point2 robotAfter{robotAligned.x + 0.30 * std::cos(thetaAlign), robotAligned.y + 0.30 * std::sin(thetaAlign)};
    auto in3 = makeBaseInput(1100.0, robotAfter, thetaAlign, ballAfter);
    in3.last_decision = out2.decision;
    auto out3 = evaluate(cfg, in3, st);
    assert(out3.decision == "turn_back");
    assert(out3.avoid_active);
    assert(out3.avoid_side == "left");
    assert(near(out3.kick_dir_field, 0.0));

    // 4. Still turning back at 20 deg -> stays turn_back
    auto in4 = makeBaseInput(1500.0, robotAfter, 20.0 * kDegToRad, ballAfter);
    in4.last_decision = out3.decision;
    auto out4 = evaluate(cfg, in4, st);
    assert(out4.decision == "turn_back");

    // 5. Heading back within 10 deg -> releases avoidance and transitions to chase
    auto in5 = makeBaseInput(1900.0, robotAfter, 5.0 * kDegToRad, ballAfter);
    in5.last_decision = out4.decision;
    auto out5 = evaluate(cfg, in5, st);
    assert(!out5.avoid_active);
    assert(out5.avoid_side == "none");
    assert(out5.decision == "chase");
}

} // namespace

int main()
{
    testBallUnknownFindsBall();
    testClearPathChaseAdjustDribble();
    testObstacleSourceVisionOnly();
    testObstacleSourceDepthOnlyAndBallExclusion();
    testObstacleSourceBoth();
    testSideSelectionByObstacleOffsetAndPreference();
    testHysteresisLatchWhenObstacleLeavesFov();
    testFullDribbleAvoidResumeSequence();
    testBackupWhenTooCloseAndMisaligned();
    testEmergencySidestepWhenObstacleBetweenRobotAndBall();
    testNonZeroBaseDirAndClockRollback();
    testTurnWalkAvoidFullSequence();
    testTurnWalkAvoidTimeoutsRealignAndResets();
    testSingleAxisBallMoveModesAndInvariant();
    testDribbleAvoidReturnHeadingSequence();

    std::cout << "All 15 dribble_avoid_logic unit tests passed." << std::endl;
    return 0;
}
