#include <maxt_pkg/maxt_nodes/qr/target_select.hpp>
#include <ros/console.h>
#include <cmath>
#include <limits>
#include <vector>

namespace maxt {
BT::PortsList TargetSelect::providedPorts() {
    return {BT::BidirectionalPort<std::vector<std::string>>("target_ids"),
            BT::OutputPort<std::string>("target_id"),
            BT::OutputPort<double>("TargetQr_x"),
            BT::OutputPort<double>("TargetQr_y")};
}

BT::NodeStatus TargetSelect::tick() {
    std::vector<std::string> ids;
    if (!getInput("target_ids", ids) || ids.empty()) return BT::NodeStatus::FAILURE;

    const auto pose = mav_.GetRawPose();
    const auto& pos = pose.pose.position;
    if (pose.header.stamp.isZero() || !std::isfinite(pos.x) || !std::isfinite(pos.y)) {
        ROS_WARN("TargetSelect: missing local position");
        return BT::NodeStatus::FAILURE;
    }

    auto nearest = ids.end();
    double best = std::numeric_limits<double>::infinity();
    QrScanMean mean;
    {
        std::lock_guard<std::mutex> lock(records_->mutex);
        for (auto it = ids.begin(); it != ids.end(); ++it) {
            const auto entry = records_->entries.find(*it);
            if (entry == records_->entries.end()) return BT::NodeStatus::FAILURE;
            const auto& point = entry->second;
            const double distance = std::hypot(point.x - pos.x, point.y - pos.y);
            if (distance < best) {
                nearest = it;
                best = distance;
                mean = point;
            }
        }
    }
    if (nearest == ids.end()) return BT::NodeStatus::FAILURE;
    const std::string selected = *nearest;
    ids.erase(nearest);
    if (!setOutput("target_id", selected) || !setOutput("TargetQr_x", mean.x) ||
        !setOutput("TargetQr_y", mean.y) || !setOutput("target_ids", ids)) {
        ROS_ERROR("TargetSelect: failed to write selected target");
        return BT::NodeStatus::FAILURE;
    }
    return BT::NodeStatus::SUCCESS;
}
}
