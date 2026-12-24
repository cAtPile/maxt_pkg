#include <maxt_pkg/maxt_nodes/sim_send_msg_node.hpp>
#include <mavkit/time.hpp>
#include <maxt_pkg/QrServoResult.h>
#include <limits>

namespace BT {

// XML 字面量携带坐标系和 XYZ，黑板也可以直接提供 PointStamped。
template <>
inline geometry_msgs::PointStamped convertFromString(StringView value) {
    const auto parts = splitString(value, ';');
    if (parts.size() != 4 || parts[0].empty()) {
        throw RuntimeError("local_position expects frame_id;x;y;z");
    }
    geometry_msgs::PointStamped position;
    position.header.frame_id = convertFromString<std::string>(parts[0]);
    position.point.x = convertFromString<double>(parts[1]);
    position.point.y = convertFromString<double>(parts[2]);
    position.point.z = convertFromString<double>(parts[3]);
    return position;
}

} // namespace BT

namespace maxt {
SimSendMsgNode::SimSendMsgNode(const std::string& name, const BT::NodeConfiguration& config,
                               mavkit::Topics topics)
    : MaxtSyncActionNode(name, config),
      publisher_(topics.advertise<maxt_pkg::QrServoResult>("/QRCode_pose/servo_result", 10)) {}

BT::PortsList SimSendMsgNode::providedPorts() {
    return {BT::InputPort<double>("longitude"), BT::InputPort<double>("latitude"),
            BT::InputPort<std::string>("qr_id"),
            BT::InputPort<geometry_msgs::PointStamped>("local_position")};
}

BT::NodeStatus SimSendMsgNode::tick() {
    maxt_pkg::QrServoResult result;
    if (!getInput("longitude", result.fix.longitude) || !getInput("latitude", result.fix.latitude) ||
        !getInput("qr_id", result.qr_id) || !getInput("local_position", result.local_position)) {
        logger_.warn("invalid or missing input");
        return BT::NodeStatus::FAILURE;
    }

    result.fix.header.stamp = mavkit::time::now();
    result.fix.altitude = std::numeric_limits<double>::quiet_NaN();
    if (result.local_position.header.stamp.isZero()) {
        result.local_position.header.stamp = result.fix.header.stamp;
    }
    publisher_.publish(result);
    return BT::NodeStatus::SUCCESS;
}

} // namespace maxt
