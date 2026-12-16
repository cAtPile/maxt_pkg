#include <maxt_pkg/maxt_nodes/log_report_node.hpp>
#include <ros/console.h>

namespace maxt {

BT::PortsList LogReportNode::providedPorts() {
    return {BT::InputPort<std::string>("input")};
}

BT::NodeStatus LogReportNode::tick() {
    std::string input;
    if (!getInput("input", input)) {
        ROS_ERROR("[LogReport] Failed to read input");
        return BT::NodeStatus::FAILURE;
    }

    ROS_INFO("%s", input.c_str());
    return BT::NodeStatus::SUCCESS;
}

} // namespace maxt
