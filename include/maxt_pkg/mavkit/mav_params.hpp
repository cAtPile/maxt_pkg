#pragma once

namespace maxt {

// 启动时的飞行参数快照。缺省值沿用各模块原有的 ROS 参数回退值。
struct MavParams {
    double heartbeat_rate = 20.0;

    struct Nav {
        double v_max = 2.5;
        double a_max = 1.2;
        double hold_timeout = 3.0;
        double slow_down_time = 1.0;
        double stop_velocity_tolerance = 0.1;
        double stop_acceleration = 1.0;
        double stop_settle_time = 0.4;
        double pid_kp = 1.0;
        double pid_ki = 0.05;
        double pid_kd = 0.0;
        bool pid_configured = false;  // ReHeading 要求显式配置三个增益。
    } nav;

    struct ReachCheck {
        double vertical_alt_tolerance = 0.1;
        double vertical_vel_tolerance = 0.2;
        double position_pose_tolerance = 0.1;
        double position_vel_tolerance = 0.2;
        double global_position_tolerance = 1.0;
        double global_altitude_tolerance = 0.5;
    } reach_check;

    struct ConnectCheck {
        double timeout = 60.0;
    } connect_check;

    struct Takeoff {
        double ascent_speed = 0.5;
        double settle_time = 0.4;
        double timeout = 30.0;
    } takeoff;

    struct TouchDown {
        double descent_speed = -0.5;
        double timeout = 60.0;
        double ground_timeout = 3.0;
        double height_tol = 0.3;
        double vel_tol = 0.2;
    } touch_down;

    struct Guidance {
        double tolerance = 5.0;
        bool downward_camera = false;
        double kp = 0.01;
    } guidance;

    struct ReHeading {
        double yaw_rate_max = 0.5;
        double yaw_acc_max = 0.5;
        double tolerance_deg = 2.0;
    } re_heading;
};

} // namespace maxt
