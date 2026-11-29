#include <maxt_pkg/maxt_nodes/target_select.hpp>
#include <ros/console.h>

namespace maxt {
BT::PortsList TargetSelect::providedPorts() {
    return {BT::InputPort<std::string>("target_id"),
            BT::OutputPort<double>("TargetQr_x"),
            BT::OutputPort<double>("TargetQr_y")};
}

BT::NodeStatus TargetSelect::tick() {
    std::string id;
    if (!getInput("target_id", id) || id.empty()) {
        ROS_WARN("TargetSelect: missing target_id");
        return BT::NodeStatus::FAILURE;
    }

    QrScanMean mean;
    {
        // 在同一把锁下复制 XY，保证两轴来自同一次巡检记录。
        std::lock_guard<std::mutex> lock(records_->mutex);
        const auto entry = records_->entries.find(id);
        if (entry == records_->entries.end()) {
            ROS_WARN_STREAM("TargetSelect: no scan record for " << id);
            return BT::NodeStatus::FAILURE;
        }
        mean = entry->second;
    }
    if (!setOutput("TargetQr_x", mean.x) || !setOutput("TargetQr_y", mean.y)) {
        ROS_ERROR("TargetSelect: failed to write target coordinates");
        return BT::NodeStatus::FAILURE;
    }
    return BT::NodeStatus::SUCCESS;
}
}
