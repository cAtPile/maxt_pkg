#include <maxt_pkg/maxt_nodes/sim_send_msg_node.hpp>
#include <mavkit/mission_topics.hpp>

namespace BT {

// XML 字面量携带坐标系和 XYZ，黑板也可以直接提供 LocalPosition。
template <>
inline mavkit::mission::LocalPosition convertFromString(StringView value) {
    const auto parts = splitString(value, ';');
    if (parts.size() != 4 || parts[0].empty()) {
        throw RuntimeError("local_position expects frame_id;x;y;z");
    }
    mavkit::mission::LocalPosition position;
    position.frame_id = convertFromString<std::string>(parts[0]);
    position.x = convertFromString<double>(parts[1]);
    position.y = convertFromString<double>(parts[2]);
    position.z = convertFromString<double>(parts[3]);
    return position;
}

} // namespace BT

namespace maxt {
SimSendMsgNode::SimSendMsgNode(const std::string& name, const BT::NodeConfiguration& config,
                               mavkit::Topics topics)
    : MaxtSyncActionNode(name, config),
      publisher_(mavkit::mission::advertiseServo(topics)) {}

BT::PortsList SimSendMsgNode::providedPorts() {
    return {BT::InputPort<double>("longitude"), BT::InputPort<double>("latitude"),
            BT::InputPort<std::string>("qr_id"),
            BT::InputPort<mavkit::mission::LocalPosition>("local_position")};
}

BT::NodeStatus SimSendMsgNode::tick() {
    double longitude, latitude;
    std::string id;
    mavkit::mission::LocalPosition position;
    if (!getInput("longitude", longitude) || !getInput("latitude", latitude) ||
        !getInput("qr_id", id) || !getInput("local_position", position)) {
        logger_.warn("invalid or missing input");
        return BT::NodeStatus::FAILURE;
    }

    mavkit::mission::publishSimulated(publisher_, id, longitude, latitude, position);
    return BT::NodeStatus::SUCCESS;
}

} // namespace maxt
