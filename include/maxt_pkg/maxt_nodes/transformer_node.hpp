#pragma once

#include <behaviortree_cpp_v3/action_node.h>

namespace maxt {

class TransformerNode : public BT::SyncActionNode {
public:
    TransformerNode(const std::string& name, const BT::NodeConfiguration& config)
        : BT::SyncActionNode(name, config) {}

    static BT::PortsList providedPorts();
    BT::NodeStatus tick() override;
};

} // namespace maxt
