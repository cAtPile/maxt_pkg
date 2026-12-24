#include <mavkit/params.hpp>
#include <xmlrpcpp/XmlRpcValue.h>
#include <stdexcept>

namespace mavkit::params {

double connectTimeout() {
    return ros::NodeHandle("~connect_check").param("timeout", 60.0);
}

Guidance guidance() {
    ros::NodeHandle nh("~guidance");
    return {nh.param("tolerance", 5.0),
            nh.param("downward_camera", false),
            nh.param("kp", 0.01)};
}

Takeoff takeoff() {
    ros::NodeHandle nh("~takeoff");
    ros::NodeHandle reach("~reach_check");
    return {nh.param("ascent_speed", 0.5),
            nh.param("timeout", 30.0),
            nh.param("settle_time", 0.4),
            reach.param("vertical_alt_tolerance", 0.1),
            reach.param("vertical_vel_tolerance", 0.2)};
}

TouchDown touchDown() {
    ros::NodeHandle nh("~touch_down");
    return {nh.param("descent_speed", -0.5),
            nh.param("timeout", 60.0),
            nh.param("ground_timeout", 3.0),
            nh.param("height_tol", 0.3),
            nh.param("vel_tol", 0.2)};
}

bool qrTargets(std::string& primary, std::vector<std::string>& reports) {
    ros::NodeHandle detector("/qr_center");
    return detector.getParam("target_id", primary) && !primary.empty() &&
           detector.getParam("report_id", reports);
}

double Mission::positionTolerance() const {
    return nh_.param("reach_check/position_pose_tolerance", 0.1);
}

double Mission::holdTimeout() const {
    return ros::NodeHandle(nh_, "nav").param("hold_timeout", 3.0);
}

std::optional<Heading> Mission::heading() const {
    Heading config;
    config.hold_timeout = nh_.param("nav/hold_timeout", 3.0);
    config.rate = nh_.param("re_heading/yaw_rate_max", 0.5);
    config.acceleration = nh_.param("re_heading/yaw_acc_max", 0.5);
    config.tolerance_deg = nh_.param("re_heading/tolerance_deg", 2.0);
    if (!nh_.getParam("nav/pid_kp", config.kp) ||
        !nh_.getParam("nav/pid_ki", config.ki) ||
        !nh_.getParam("nav/pid_kd", config.kd)) {
        return std::nullopt;
    }
    return config;
}

Scalar Mission::scalar(const std::string& name) const {
    XmlRpc::XmlRpcValue value;
    if (!nh_.getParam(name, value)) {
        throw std::runtime_error("Missing ROS parameter: " + nh_.resolveName(name));
    }
    switch (value.getType()) {
        case XmlRpc::XmlRpcValue::TypeBoolean:
            return static_cast<bool>(value);
        case XmlRpc::XmlRpcValue::TypeInt:
            return static_cast<int>(value);
        case XmlRpc::XmlRpcValue::TypeDouble:
            return static_cast<double>(value);
        case XmlRpc::XmlRpcValue::TypeString:
            return static_cast<const std::string&>(value);
        default:
            throw std::runtime_error("Expected a scalar parameter: " + name);
    }
}

} // namespace mavkit::params
