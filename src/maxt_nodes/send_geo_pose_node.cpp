#include <maxt_pkg/maxt_nodes/send_geo_pose_node.hpp>

namespace maxt {
SendGeoPoseNode::SendGeoPoseNode(const std::string& name,
                               const BT::NodeConfiguration& config, mavkit::Topics topics)
    : MaxtSyncActionNode(name, config), publisher_(topics) {}

BT::PortsList SendGeoPoseNode::providedPorts() {
    return {BT::InputPort<std::string>("msg")};
}

BT::NodeStatus SendGeoPoseNode::tick() {
    const auto qr_id = getInput<std::string>("msg");
    if (!qr_id) {
        logger_.warn("missing QR message: {}", qr_id.error());
        return BT::NodeStatus::FAILURE;
    }

    mavkit::GlobalPose sent;
    const auto status = publisher_.publish(qr_id.value(), 2.0, sent);
    using Status = mavkit::mission::GeoPublisher::Status;
    if (status != Status::Sent) {
        logger_.warn("{}", status == Status::MissingFix
            ? "no valid recent GPS, skipping send"
            : "no valid recent local position, skipping send");
        return BT::NodeStatus::FAILURE;
    }
    logger_.info("sent latitude={:.9f} longitude={:.9f} altitude={:.3f}",
                 sent.latitude, sent.longitude, sent.altitude);
    return BT::NodeStatus::SUCCESS;
}

} // namespace maxt
