#include <maxt_pkg/maxt_nodes/log_report_node.hpp>

namespace maxt {
BT::PortsList LogReportNode::providedPorts() {
    return {BT::InputPort<std::string>("input")};
}

BT::NodeStatus LogReportNode::tick() {
    std::string input;
    if (!getInput("input", input)) {
        logger_.error("Failed to read input");
        return BT::NodeStatus::FAILURE;
    }

    logger_.info("{}", input);
    return BT::NodeStatus::SUCCESS;
}

} // namespace maxt
