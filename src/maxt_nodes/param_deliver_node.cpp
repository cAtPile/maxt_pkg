#include <maxt_pkg/maxt_nodes/param_deliver_node.hpp>

namespace maxt {
BT::PortsList ParamDeliverNode::providedPorts() {
    return {
        BT::InputPort<std::string>("launch_param"),
        BT::OutputPort<>("blackboard_param")
    };
}

BT::NodeStatus ParamDeliverNode::tick() {
    std::string param;
    if (!getInput("launch_param", param) || param.empty()) {
        logger_.error("launch_param is required");
        return BT::NodeStatus::FAILURE;
    }

    try {
        const auto value = params_.scalar(param);

        const auto result = std::visit([this](const auto& scalar) {
            return setOutput("blackboard_param", scalar);
        }, value);
        if (!result) {
            logger_.error("{}: {}", param, result.error());
            return BT::NodeStatus::FAILURE;
        }
    } catch (const std::exception& error) {
        logger_.error("{}: {}", param, error.what());
        return BT::NodeStatus::FAILURE;
    }
    return BT::NodeStatus::SUCCESS;
}

} // namespace maxt
