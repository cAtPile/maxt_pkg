#include <maxt_pkg/mavkit/maxt_mav.hpp>
#include <cmath>

namespace maxt {

bool MavKit::loadParams() {
    const MavParams defaults;
    params_ = defaults;
    nh_.param("heartbeat_rate", params_.heartbeat_rate, defaults.heartbeat_rate);

    auto& nav = params_.nav;
    nh_.param("nav/v_max", nav.v_max, defaults.nav.v_max);
    nh_.param("nav/a_max", nav.a_max, defaults.nav.a_max);
    nh_.param("nav/hold_timeout", nav.hold_timeout, defaults.nav.hold_timeout);
    nh_.param("nav/slow_down_time", nav.slow_down_time, defaults.nav.slow_down_time);
    nh_.param("nav/stop_velocity_tolerance", nav.stop_velocity_tolerance, defaults.nav.stop_velocity_tolerance);
    nh_.param("nav/stop_acceleration", nav.stop_acceleration, defaults.nav.stop_acceleration);
    nh_.param("nav/stop_settle_time", nav.stop_settle_time, defaults.nav.stop_settle_time);
    if (!std::isfinite(nav.slow_down_time) || nav.slow_down_time <= 0.0 ||
        !std::isfinite(nav.stop_acceleration) || nav.stop_acceleration <= 0.0 ||
        !std::isfinite(nav.stop_velocity_tolerance) || nav.stop_velocity_tolerance <= 0.0 ||
        !std::isfinite(nav.stop_settle_time) || nav.stop_settle_time <= 0.0) {
        ROS_ERROR("Invalid nav stop limits: all values must be finite and positive.");
        return false;
    }

    const bool has_kp = nh_.getParam("nav/pid_kp", nav.pid_kp);
    const bool has_ki = nh_.getParam("nav/pid_ki", nav.pid_ki);
    const bool has_kd = nh_.getParam("nav/pid_kd", nav.pid_kd);
    nav.pid_configured = has_kp && has_ki && has_kd;

    auto& reach_check = params_.reach_check;
    nh_.param("reach_check/vertical_alt_tolerance", reach_check.vertical_alt_tolerance, defaults.reach_check.vertical_alt_tolerance);
    nh_.param("reach_check/vertical_vel_tolerance", reach_check.vertical_vel_tolerance, defaults.reach_check.vertical_vel_tolerance);
    nh_.param("reach_check/position_pose_tolerance", reach_check.position_pose_tolerance, defaults.reach_check.position_pose_tolerance);
    nh_.param("reach_check/position_vel_tolerance", reach_check.position_vel_tolerance, defaults.reach_check.position_vel_tolerance);
    nh_.param("reach_check/global_position_tolerance", reach_check.global_position_tolerance, defaults.reach_check.global_position_tolerance);
    nh_.param("reach_check/global_altitude_tolerance", reach_check.global_altitude_tolerance, defaults.reach_check.global_altitude_tolerance);

    auto& connect_check = params_.connect_check;
    nh_.param("connect_check/timeout", connect_check.timeout, defaults.connect_check.timeout);

    auto& takeoff = params_.takeoff;
    nh_.param("takeoff/ascent_speed", takeoff.ascent_speed, defaults.takeoff.ascent_speed);
    nh_.param("takeoff/settle_time", takeoff.settle_time, defaults.takeoff.settle_time);
    nh_.param("takeoff/timeout", takeoff.timeout, defaults.takeoff.timeout);

    auto& touch_down = params_.touch_down;
    nh_.param("touch_down/descent_speed", touch_down.descent_speed, defaults.touch_down.descent_speed);
    nh_.param("touch_down/timeout", touch_down.timeout, defaults.touch_down.timeout);
    nh_.param("touch_down/ground_timeout", touch_down.ground_timeout, defaults.touch_down.ground_timeout);
    nh_.param("touch_down/height_tol", touch_down.height_tol, defaults.touch_down.height_tol);
    nh_.param("touch_down/vel_tol", touch_down.vel_tol, defaults.touch_down.vel_tol);

    auto& guidance = params_.guidance;
    nh_.param("guidance/tolerance", guidance.tolerance, defaults.guidance.tolerance);
    nh_.param("guidance/downward_camera", guidance.downward_camera, defaults.guidance.downward_camera);
    nh_.param("guidance/kp", guidance.kp, defaults.guidance.kp);

    auto& re_heading = params_.re_heading;
    nh_.param("re_heading/yaw_rate_max", re_heading.yaw_rate_max, defaults.re_heading.yaw_rate_max);
    nh_.param("re_heading/yaw_acc_max", re_heading.yaw_acc_max, defaults.re_heading.yaw_acc_max);
    nh_.param("re_heading/tolerance_deg", re_heading.tolerance_deg, defaults.re_heading.tolerance_deg);
    return true;
}

} // namespace maxt
