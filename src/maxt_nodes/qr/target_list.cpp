#include <maxt_pkg/maxt_nodes/qr/target_list.hpp>
#include <ros/console.h>
#include <algorithm>
#include <vector>

namespace maxt {
BT::PortsList TargetList::providedPorts() {
    return {BT::OutputPort<std::vector<std::string>>("target_ids"),
            BT::OutputPort<int>("target_num")};
}

BT::NodeStatus TargetList::tick() {
    ros::NodeHandle detector("/qr_center");
    std::string primary;
    std::vector<std::string> reports;
    if (!detector.getParam("target_id", primary) || primary.empty() ||
        !detector.getParam("report_id", reports)) {
        ROS_ERROR("TargetList: invalid qr_center target_id or report_id");
        return BT::NodeStatus::FAILURE;
    }

    // 每次执行都按识别配置重建列表，重复编号只计一次。
    std::vector<std::string> ids{primary};
    for (const auto& id : reports) {
        if (!id.empty() && std::find(ids.begin(), ids.end(), id) == ids.end())
            ids.push_back(id);
    }
    {
        // 未在本次巡检中出现的配置编号不占用伺服次数。
        std::lock_guard<std::mutex> lock(records_->mutex);
        ids.erase(std::remove_if(ids.begin(), ids.end(), [&](const std::string& id) {
            return records_->entries.count(id) == 0;
        }), ids.end());
    }
    if (!setOutput("target_ids", ids) || !setOutput("target_num", static_cast<int>(ids.size())))
        return BT::NodeStatus::FAILURE;
    return BT::NodeStatus::SUCCESS;
}
}
