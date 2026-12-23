#pragma once

#include <maxt_pkg/maxt_nodes/action_node.hpp>

namespace maxt {

class TransformerNode : public MaxtSyncActionNode {
public:
    TransformerNode(const std::string& name, const BT::NodeConfiguration& config)
        : MaxtSyncActionNode(name, config) {}

    static BT::PortsList providedPorts();
    BT::NodeStatus tick() override;
};

} // namespace maxt
