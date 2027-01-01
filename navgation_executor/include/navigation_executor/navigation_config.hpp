#pragma once

namespace maxt {

struct NavigationConfig {
    double v_max{6.0};
    double a_max{2.0};
    double curve_timeout{60.0};
    double aligning_timeout{3.0};
    double nav_timeout{60.0};
    double slow_down_time{1.0};
    double stop_acceleration{1.0};
    double stop_velocity_tolerance{0.1};
    double stop_settle_time{0.4};
    double pid_kp{1.0};
    double pid_ki{0.05};
    double pid_kd{0.0};
    double position_tolerance{0.1};
    double velocity_tolerance{0.2};
    double yaw_tolerance_deg{2.0};
};

// 传入加载 nav.yaml 的节点句柄。只在初始化时读取，心跳不访问参数服务器。
template <class NodeHandle>
NavigationConfig loadNavigationConfig(const NodeHandle& nh) {
    NavigationConfig c;
    auto read = [&](const char* key, double& value) {
        value = nh.param(key, value);
    };
    read("nav/v_max", c.v_max);
    read("nav/a_max", c.a_max);
    read("nav/curve_timeout", c.curve_timeout);
    read("nav/hold_timeout", c.aligning_timeout);
    read("nav/aligning_timeout", c.aligning_timeout);
    read("nav/timeout", c.nav_timeout);
    read("nav/slow_down_time", c.slow_down_time);
    read("nav/stop_acceleration", c.stop_acceleration);
    read("nav/stop_velocity_tolerance", c.stop_velocity_tolerance);
    read("nav/stop_settle_time", c.stop_settle_time);
    read("nav/pid_kp", c.pid_kp);
    read("nav/pid_ki", c.pid_ki);
    read("nav/pid_kd", c.pid_kd);
    read("reach_check/position_pose_tolerance", c.position_tolerance);
    read("reach_check/position_vel_tolerance", c.velocity_tolerance);
    read("re_heading/tolerance_deg", c.yaw_tolerance_deg);
    return c;
}

}  // namespace maxt
